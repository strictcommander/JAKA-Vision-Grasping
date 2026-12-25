"""仅使用离线仿真，不创建网络连接。"""
import ctypes as C
from collections import deque
from itertools import count
from math import radians
from threading import Event, Thread, get_ident
import unittest
from unittest.mock import Mock, patch

import arm_motion as m


START = (0., 100., 130., 179., 0., 45.)
END = (24., 100., 130., 179., 0., 45.)
DOWN = (24., 100., 75., 179., 0., 45.)
LIMITS = (360., 125., 130., 360., 120., 360.)


def joints(p):
    return tuple(x/10 for x in p[:5]) + (p[5]+304.,)


def home():
    return dict(controller_ip=m.CONTROLLER[0], joint_units="deg", pose_units=["mm"]*3+["deg"]*3,
                current_tool_id=2, current_user_id=1, actual_position=START,
                joint_actual_position=joints(START))


class _Offline(unittest.TestCase):
    def setUp(self):
        # 即便后续改写控制器入口，测试也不得打开网络或装载真实设备库。
        for forbidden in (patch("socket.create_connection", side_effect=AssertionError("禁止连接网络")),
                          patch.object(m.C, "CDLL", side_effect=AssertionError("禁止装载设备库"))):
            forbidden.start()
            self.addCleanup(forbidden.stop)
        self.state = dict(task_mode=1, task_state=4, interp_state=0, errcode="0x0", errmsg="",
                          powered_on=1, enabled=True, inpos=True, paused=False, drag_status=False,
                          on_soft_limit=0, emergency_stop=0, protective_stop=0, curr_tcp_trans_vel=0.,
                          current_tool_id=2, current_user_id=1, actual_position=list(START),
                          joint_actual_position=list(joints(START)), rapidrate=.8, motion_line=0)
        reader = patch.object(m, "_receive", return_value=self.state)
        self.receive = reader.start()
        self.addCleanup(reader.stop)


class Fake:
    def prepare_motion(self):
        self.watchdog = True

    def __init__(self):
        self.frame, self.valid = (2, 1), True
        self.watchdog = False
        self.routes = m.WeakSet()
        self.check_mode = Mock()
        self.point = m._Point(START, joints(START))
        self.moves = []
        self.abort, self.close = Mock(), Mock()
        self.idle = True
        self.frames = deque()

    def sample(self):
        if self.frames:
            self.point, self.idle = self.frames.popleft()
        return self.point, self.idle, .8

    def start(self, pose, speed, wrist, linear_accel, wrist_accel):
        self.moves.append((pose, speed))
        self.point = m._Point(pose, joints(pose))

    def forward(self, q):
        return tuple(x*10 for x in q[:5]) + (q[5]-304.,)

    def inverse(self, q, p):
        return joints(p)

    def trajectory(self, *points):
        """只在收到整段目标后，依次上报多帧在途位置，最后一帧才报告空闲。"""
        def send(pose, speed, wrist, linear_accel, wrist_accel):
            self.moves.append((pose, speed))
            self.frames.extend((pt, False) for pt in points)
            self.frames.append((m._Point(pose, joints(pose)), True))
        self.start = send

    def feedback(self, *rows):
        """下发后按指定顺序报告位姿和空闲标志，读完后保持最后一帧。"""
        def send(pose, speed, wrist, linear_accel, wrist_accel):
            self.moves.append((pose, speed))
            self.frames.extend((m._Point(p, joints(p)), idle) for p, idle in rows)
        self.start = send


class TestArm(_Offline):
    def setUp(self):
        super().setUp()
        self.stop, self.fake = Event(), Fake()
        sim = patch.object(m, "_Controller", return_value=self.fake)
        self.factory = sim.start()
        self.addCleanup(sim.stop)

    def test_connection_reuses_driver_but_never_path_or_start_pose(self):
        connection = m.ArmConnection()
        self.addCleanup(connection.close)
        with m.Arm(home(), self.stop, connection=connection) as first:
            first.preflight([END, DOWN])
            first.move(END)
        self.fake.close.assert_not_called()
        # 两次点击之间人为改变起点，第二次必须重新读取并从当前关节重新预检。
        new = (15., *START[1:])
        self.fake.point = m._Point(new, joints(new))
        self.fake.inverse = Mock(wraps=self.fake.inverse)
        with m.Arm(home(), Event(), connection=connection) as second:
            self.assertEqual(second.read()["actual_position"], list(new))
            with self.assertRaisesRegex(ValueError, "预检顺序"):
                second.move(DOWN)
            self.assertEqual([p for p, _ in self.fake.moves], [END])
            second.preflight([START], home_end=True)
            self.assertEqual(self.fake.inverse.call_args_list[0].args[0], joints(new))
            second.move(START)
        self.factory.assert_called_once_with((2, 1))
        self.assertEqual([p for p, _ in self.fake.moves], [END, START])
        self.fake.close.assert_not_called()
        connection.close()
        connection.close()
        self.fake.close.assert_called_once()

    def test_connection_rejects_concurrent_work_and_discards_invalid_session(self):
        connection = m.ArmConnection()
        self.addCleanup(connection.close)
        replacement = Fake()
        self.factory.side_effect = [self.fake, replacement]
        with m.Arm(home(), self.stop, connection=connection):
            with self.assertRaises(RuntimeError):
                connection.close()
            with self.assertRaises(RuntimeError), m.Arm(home(), Event(), connection=connection):
                self.fail("不能并发占用同一控制器")
            self.fake.close.assert_not_called()
            self.fake.valid = False
        self.fake.close.assert_called_once()
        with m.Arm(home(), Event(), connection=connection) as arm:
            arm.read()
        self.assertEqual(self.factory.call_count, 2)
        connection.close()
        replacement.close.assert_called_once()

    def test_final_fk_error_after_confirmed_idle_does_not_abort_again(self):
        route = [END, DOWN, END, START]
        send = self.fake.start
        def arrive(pose, speed, wrist, *accel):
            send(pose, speed, wrist, *accel)
            if len(self.fake.moves) == 4:
                self.fake.forward = Mock(side_effect=RuntimeError("模拟到位后正解复查异常"))
        self.fake.start = arrive
        with m.Arm(home(), self.stop) as arm:
            arm.preflight(route, home_end=True)
            for pose in route[:-1]:
                arm.move(pose)
            with self.assertRaisesRegex(RuntimeError, "模拟到位后正解复查异常"):
                arm.move(START)
        self.assertTrue(self.fake.idle)
        self.assertEqual(self.fake.point.pose, START)
        self.assertEqual([p for p, _ in self.fake.moves], route)
        self.fake.abort.assert_not_called()

    def test_read_and_preflight_never_move(self):
        with m.Arm(home(), self.stop) as arm:
            self.assertEqual(arm.read()["joint_actual_position"], list(joints(START)))
            arm.preflight([END, DOWN, END, START], home_end=True)
            self.assertEqual(arm.read()["actual_position"], list(START))
            self.assertEqual(self.fake.moves, [])
        self.fake.close.assert_called_once()

    def test_multiple_cached_routes_same_sdk_without_repeat_inverse(self):
        shared = m.ArmConnection()
        self.addCleanup(shared.close)
        routes = []
        poses = [(END,DOWN,END,START), (END,START), ((-15.,*END[1:]),START)]
        with m.Arm(home(), self.stop, connection=shared) as planning:
            for steps in poses:
                planning.preflight(steps, home_end=True)
                route = planning.take_route()
                self.assertTrue(planning.route_valid(route))
                with self.assertRaisesRegex(ValueError, "预检顺序"):
                    planning.move(steps[0])
                with self.assertRaises(TypeError):
                    route.segments[0][1][0] = None
                with self.assertRaises(AttributeError):
                    route.frame = (3,1)
                routes.append(route)
        self.assertFalse(self.fake.moves)
        self.assertFalse(planning.route_valid(routes[0]))
        self.fake.inverse = Mock(side_effect=AssertionError("不应重复求逆解"))
        with m.Arm(home(), self.stop, connection=shared) as arm:
            with patch.object(self.fake,"sample",side_effect=AssertionError("不应接触设备")):
                self.assertTrue(all(arm.route_valid(r) for r in routes))
            for i in (0, 1, 2, 0):
                arm.use_route(routes[i])
                for pose in poses[i]:
                    arm.move(pose)
        self.assertEqual([p for p, v in self.fake.moves],list(poses[0]+poses[1]+poses[2]+poses[0]))
        self.assertEqual(self.fake.check_mode.call_count,4)
        self.fake.inverse.assert_not_called()
        self.factory.assert_called_once()

    def test_cached_route_not_transferable_to_other_home_frame_or_driver(self):
        shared = m.ArmConnection()
        self.addCleanup(shared.close)
        with m.Arm(home(), self.stop, connection=shared) as planning:
            planning.preflight([END, START],home_end=True)
            route = planning.take_route()
        other = (1., *START[1:])
        changed = dict(home(), actual_position=other, joint_actual_position=joints(other))
        with m.Arm(changed,self.stop,connection=shared) as arm:
            self.assertFalse(arm.route_valid(route))
            with self.assertRaisesRegex(ValueError,"初始位"):
                arm.use_route(route)
        with m.Arm(home(),self.stop,connection=shared) as arm:
            self.fake.frame = (3,1)
            self.assertFalse(arm.route_valid(route))
            self.fake.frame = (2,1)
            self.fake.valid = False
            self.assertFalse(arm.route_valid(route))
        self.factory.return_value = replacement = Fake()
        with m.Arm(home(),self.stop,connection=shared) as arm:
            self.assertFalse(arm.route_valid(route))
            with self.assertRaisesRegex(ValueError,"机械臂会话"):
                arm.use_route(route)
        self.assertFalse(self.fake.moves or replacement.moves)

    def test_cached_route_load_rechecks_idle_position_mode_and_stop(self):
        with m.Arm(home(),self.stop) as arm:
            arm.preflight([END, START],home_end=True)
            route = arm.take_route()
            self.fake.check_mode.side_effect = RuntimeError("模拟控制器报警")
            with self.assertRaisesRegex(RuntimeError,"模拟控制器报警"):
                arm.use_route(route)
            self.fake.check_mode.side_effect = None
            self.fake.idle = False
            with self.assertRaisesRegex(RuntimeError,"停稳"):
                arm.use_route(route)
            self.fake.idle = True
            self.fake.point = m._Point(END, joints(END))
            with self.assertRaisesRegex(RuntimeError,"起点"):
                arm.use_route(route)
            self.fake.point = m._Point(START, joints(START))
            with self.assertRaisesRegex(ValueError,"预检顺序"):
                arm.move(END)
            self.stop.set()
            with self.assertRaises(InterruptedError):
                arm.use_route(route)
        self.assertFalse(self.fake.moves)

    def test_incomplete_failed_or_issued_route_not_exported_or_overwritten(self):
        with m.Arm(home(),self.stop) as arm:
            arm.preflight([END])
            with self.assertRaisesRegex(ValueError,"往返"):
                arm.take_route()
            with self.assertRaises(m.Unreachable):
                arm.preflight([END],home_end=True)
            with self.assertRaisesRegex(ValueError,"预检顺序"):
                arm.move(END)
            arm.preflight([END, START],home_end=True)
            route = arm.take_route()
            arm.use_route(route)
            with self.assertRaisesRegex(RuntimeError,"未执行完"):
                arm.preflight([DOWN])
            arm.move(END)
            with self.assertRaisesRegex(RuntimeError,"未执行完"):
                arm.use_route(route)
            with self.assertRaisesRegex(ValueError,"往返"):
                arm.take_route()
            arm.move(START)
        self.assertEqual([p for p, v in self.fake.moves],[END,START])

    def test_measured_tolerances_do_not_change_planned_tolerances(self):
        self.assertEqual((m.POS_TOL, m.ROT_TOL, m.JOINT_TOL), (.5, .25, .75))
        self.assertEqual((m.FEEDBACK_MM, m.FEEDBACK_DEG, m.FEEDBACK_JOINT), (1., .5, 1.))
        target = m._Point(END, joints(END))
        for mm, angle, joint, accepted in ((1., 0., 0., True), (0., .499, 0., True),
                                            (0., 0., 1., True), (1.001, 0., 0., False),
                                            (0., .501, 0., False), (0., 0., 1.001, False)):
            with self.subTest(mm=mm, angle=angle, joint=joint):
                pose = (END[0]-mm, *END[1:5], END[5]-angle)
                point = m._Point(pose, (*target.joints[:5], target.joints[5]-joint))
                self.assertEqual(point.measured_at(target), accepted)
                self.assertFalse(point.matches(target))

    def test_new_feedback_tolerance_does_not_relax_inverse_validation(self):
        with m.Arm(home(), self.stop) as arm:
            def inaccurate(q, pose):
                return joints((pose[0]+.8, *pose[1:]))
            self.fake.inverse = inaccurate
            with self.assertRaisesRegex(ValueError, "关节逆解"):
                arm.preflight([END])
        self.assertFalse(self.fake.moves)

    def test_wrong_order_invalidates_remaining_plan(self):
        with m.Arm(home(), self.stop) as arm:
            arm.preflight([END, DOWN])
            for p in [DOWN, END]:
                with self.assertRaises(ValueError):
                    arm.move(p)
        self.assertFalse(self.fake.moves)

    def test_normal_route_can_rise_above_home_and_return(self):
        above = (*START[:2], START[2]+40., *START[3:])
        self.fake.inverse = Mock(wraps=self.fake.inverse)
        with m.Arm(home(), self.stop, speed=m.MotionSpeed(40.)) as arm:
            self.assertTrue(arm.can_reach(above))
            self.fake.inverse.reset_mock()
            arm.preflight([above, START], home_end=True)
            self.assertEqual([c.args[1][2] for c in self.fake.inverse.call_args_list],
                             [140., 150., 160., 170., 160., 150., 140., 130.])
            self.assertFalse(self.fake.moves)
            self.assertEqual(arm.move(above)["actual_position"], list(above))
            self.assertEqual(arm.move(START)["actual_position"], list(START))
        self.assertEqual(self.fake.moves, [(above, m.VERTICAL), (START, m.VERTICAL)])
        self.fake.abort.assert_not_called()

    def test_returning_from_above_turns_at_actual_height_then_descends(self):
        start = (24., 100., 152., 179., 0., 39.)
        turn = (24., 100., 152., 180., 0., 39.)
        arrive = (*START[:3], *turn[3:])
        route = (turn, arrive, START)
        self.fake.point = m._Point(start, joints(start))
        self.fake.inverse = Mock(wraps=self.fake.inverse)
        with m.Arm(home(), self.stop, returning=True) as arm:
            self.assertEqual(arm.read()["actual_position"], list(start))
            arm.preflight(route, home_end=True, returning=True)
            samples = [c.args[1] for c in self.fake.inverse.call_args_list]
            self.assertEqual(samples[0][2], start[2])
            self.assertTrue(all(a[2] >= b[2] for a, b in zip([start, *samples], samples)))
            self.assertFalse(self.fake.moves)
            for pose in route:
                arm.move(pose)
            self.assertEqual(arm.read()["actual_position"], list(START))
        self.assertEqual([p for p, _ in self.fake.moves], list(route))
        self.fake.abort.assert_not_called()

    def test_return_origin_keeps_first_verified_height_despite_feedback_jitter(self):
        start = (24., 100., 152., 179., 0., 39.)
        turn = (*start[:3], 180., 0., 39.)
        self.fake.point = m._Point(start, joints(start))
        with m.Arm(home(), self.stop, returning=True) as arm:
            jitter = (*start[:2], 152.001, *start[3:])
            self.fake.point = m._Point(jitter, joints(jitter))
            self.assertEqual(arm.read()["actual_position"], list(jitter))
            self.assertEqual(arm.origin()["actual_position"], list(start))
            arm.preflight([turn, START], home_end=True, returning=True)
            arm.preflight([(*jitter[:3], *turn[3:]), START], home_end=True, returning=True)
        self.assertFalse(self.fake.moves)

    def test_high_return_requires_explicit_home_plan(self):
        start = (24., 100., 152., 179., 0., 39.)
        self.fake.point = m._Point(start, joints(start))
        with m.Arm(home(), self.stop, returning=True) as arm:
            for home_end, returning in ((False, False), (True, False), (False, True)):
                with self.subTest(home_end=home_end, returning=returning), self.assertRaises(ValueError):
                    arm.preflight([START], home_end=home_end, returning=returning)
            with self.assertRaises(ValueError):
                arm.preflight([END], home_end=True, returning=True)
            with self.assertRaises(ValueError):
                arm.move(END)
        self.assertFalse(self.fake.moves)

    def test_return_can_rise_above_both_start_and_home(self):
        start = (24., 100., 152., 179., 0., 39.)
        self.fake.point = m._Point(start, joints(start))
        route = [(*start[:2], z, *start[3:]) for z in (145., 168.)] + [START]
        with m.Arm(home(), self.stop, returning=True) as arm:
            arm.preflight(route, home_end=True, returning=True)
            for pose in route:
                self.assertEqual(arm.move(pose)["actual_position"], list(pose))
        self.assertEqual([q for q, _ in self.fake.moves], route)

    def test_intermediate_joint_margin_above_home_still_blocks_entire_route(self):
        above = (*START[:2], 170., *START[3:])
        def inverse(q, pose):
            v = list(joints(pose))
            if pose[2] == 150.:
                v[4] = -119.5
            return v
        self.fake.inverse = inverse
        with m.Arm(home(), self.stop) as arm:
            self.assertTrue(arm.can_reach(above))
            with self.assertRaisesRegex(m.Unreachable, "第 5 关节"):
                arm.preflight([above, START], home_end=True)
            with self.assertRaisesRegex(ValueError, "预检顺序"):
                arm.move(above)
        self.assertFalse(self.fake.moves)

    def test_preflight_starts_from_measured_z_without_clipping(self):
        p = (*START[:2], 160., *START[3:])
        self.fake.point = m._Point(p, joints(p))
        self.fake.inverse = Mock(wraps=self.fake.inverse)
        with m.Arm(home(), self.stop) as arm:
            self.assertEqual(arm.read()["actual_position"][2], p[2])
            arm.preflight([START], home_end=True)
            self.assertEqual([c.args[1][2] for c in self.fake.inverse.call_args_list], [150., 140., 130.])
        self.assertFalse(self.fake.moves)

    def test_z_drift_from_checked_line_aborts_even_above_home(self):
        start = (*START[:2], 165., *START[3:])
        target = (*END[:2], 165., *END[3:])
        off_line = (12., 100., 166.2, *START[3:])
        still_off = (13., 100., 166.2, *START[3:])
        self.fake.point = m._Point(start, joints(start))
        self.fake.trajectory(m._Point(off_line, joints(off_line)), m._Point(still_off, joints(still_off)))
        with m.Arm(home(), self.stop) as arm:
            arm.preflight([target, START], home_end=True)
            with self.assertRaisesRegex(RuntimeError, "偏离预检直线"):
                arm.move(target)
        self.assertEqual([q for q, _ in self.fake.moves], [target])
        self.fake.abort.assert_called_once()
        self.assertEqual(self.fake.point.pose, still_off)

    def test_invalid_speed_before_connection(self):
        for value in (True, 1.99, 1000.01, "10", None, float("nan"), float("inf")):
            with self.subTest(value=value), self.assertRaises(ValueError):
                m.Arm(home(), self.stop, speed=m.MotionSpeed(value))
        for value in (True, .99, m.MAX_WRIST+.01, "10", None, float("nan"), float("inf")):
            with self.subTest(wrist=value), self.assertRaises(ValueError):
                m.Arm(home(), self.stop, speed=m.MotionSpeed(10.,value))
        for field in ("up","down"):
            for value in (True, 1.99, 30.01, "10", None, float("nan"), float("inf")):
                with self.subTest(field=field,value=value), self.assertRaises(ValueError):
                    m.Arm(home(), self.stop, speed=m.MotionSpeed(**{field:value}))
        self.factory.assert_not_called()

    def test_outbound_and_return_use_separate_limits_on_the_same_path(self):
        self.assertEqual((m.MIN_WRIST, m.MAX_WRIST), (1.,180.))
        turn = (*END[:5], 15.)
        self.fake.start = Mock(wraps=self.fake.start)
        with m.Arm(home(), self.stop, speed=m.MotionSpeed(1000.,180.)) as arm:
            arm.preflight([END, turn, END, START], home_end=True)
            arm.move(END)
            arm.move(turn)
            arm.set_speed(m.MotionSpeed(34.,7.))
            arm.move(END)
            arm.move(START)
        calls = [c.args for c in self.fake.start.call_args_list]
        self.assertEqual(calls, [(END,1000.,180.,40.,10.),(turn,1000.,180.,40.,10.),
                                 (END,34.,7.,40.,10.),(START,34.,7.,40.,10.)])

    def test_acceleration_limits_and_defaults(self):
        for key, default, upper in (("linear_accel",40.,1000.), ("wrist_accel",10.,360.),
                                    ("down_accel",40.,1000.), ("up_accel",40.,1000.)):
            self.assertEqual(getattr(m.MotionSpeed(8.,5.,9.,10.), key), default)
            for v in (1., upper):
                self.assertEqual(getattr(m.MotionSpeed(**{key:v}), key), v)
            for v in (True, None, "2", 0., .99, upper+.01, float("nan"), float("inf")):
                with self.subTest(key=key,value=v), self.assertRaises(ValueError):
                    m.MotionSpeed(**{key:v})

    def test_independent_acceleration_for_six_segments(self):
        turn = (*END[:5], 15.)
        down = (*DOWN[:5], 15.)
        self.fake.start = Mock(wraps=self.fake.start)
        outbound = m.MotionSpeed(90,25,11,9,1000,360,999,22)
        inbound = m.MotionSpeed(60,16,8,18,921,348,24,1000)
        with m.Arm(home(), self.stop, speed=outbound) as arm:
            arm.preflight([END, turn, down, turn, END, START], home_end=True)
            route = arm.take_route()
            arm.use_route(route)
            for target in (END, turn, down):
                arm.move(target)
            arm.set_speed(inbound)
            for target in (turn, END, START):
                arm.move(target)
        self.assertEqual([call.args for call in self.fake.start.call_args_list], [
            (END,90,25,1000,360), (turn,90,25,1000,360), (down,11,25,999,360),
            (turn,18,16,1000,348), (END,60,16,921,348), (START,60,16,921,348)])

    def test_diagonal_acceleration_limits_only_vertical_component(self):
        target = (24.,100.,112., *START[3:])
        speed = m.MotionSpeed(linear_accel=1000, down_accel=300, up_accel=480)
        self.fake.start = Mock(wraps=self.fake.start)
        with m.Arm(home(), self.stop, speed=speed) as arm:
            arm.preflight([target, START], home_end=True)
            arm.move(target)
            arm.move(START)
        self.assertEqual([call.args[3] for call in self.fake.start.call_args_list], [500.,800.])

    def test_synchronous_move_respects_both_acceleration_limits(self):
        end = (*END[:5], 33.)
        self.fake.start = Mock(wraps=self.fake.start)
        with m.Arm(home(), self.stop, speed=m.MotionSpeed(linear_accel=1000, wrist_accel=360)) as arm:
            arm.preflight([end, START], home_end=True)
            arm.move(end)
            arm.set_speed(m.MotionSpeed(linear_accel=680, wrist_accel=350))
            arm.move(START)
        first, second = [c.args for c in self.fake.start.call_args_list]
        self.assertAlmostEqual(first[3], 720.)
        self.assertEqual(first[4], 360.)
        self.assertEqual(second[3:], (680.,350.))

    def test_retreat_preserves_original_acceleration_limits_near_joint_limit(self):
        start = (72., *START[1:5], 55.5)
        self.fake.point = m._Point(start, joints(start))
        self.fake.start = Mock(wraps=self.fake.start)
        speeds = m.MotionSpeed(150.,75.,linear_accel=1000.,wrist_accel=360.)
        with m.Arm(home(), self.stop, speed=speeds, returning=True) as arm:
            arm.preflight([START], home_end=True, returning=True)
            arm.move(START)
        self.fake.start.assert_called_once_with(START,10.,5.,40.,10.)

    def test_standby_does_not_interrupt_route_or_override_stop(self):
        with m.Arm(home(), self.stop) as arm:
            arm.preflight([END])
            with self.assertRaisesRegex(RuntimeError, "已有任务"):
                arm.prepare_standby()
            self.stop.set()
            with self.assertRaises(InterruptedError):
                arm.prepare_standby()
            self.assertFalse(arm.watchdog_ready)
        self.assertFalse(self.fake.moves)

    def test_deadline_accounts_for_lower_acceleration(self):
        # 25 mm，1 mm/s²，三角形速度曲线需要 10 秒。不能套用默认加速度的超时值。
        target = (25., *START[1:])
        positions = [(.5*t*t if t <= 5 else 25.-.5*(10.-t)**2, *START[1:]) for t in range(1,10)]
        self.fake.trajectory(*(m._Point(p, joints(p)) for p in positions))
        read, clock = self.fake.sample, [0.]
        def sample():
            if self.fake.frames:
                clock[0] += 1.
            point, idle, _ = read()
            return point, idle, 1.
        self.fake.sample = sample
        with m.Arm(home(), self.stop, speed=m.MotionSpeed(200.,30.,linear_accel=1.)) as arm:
            arm.preflight([target])
            with patch.object(m,"monotonic",side_effect=lambda:clock[0]), \
                    patch.object(arm._hand_pending,"wait",return_value=False):
                arm.move(target)
        self.assertEqual(clock[0],10.)
        self.fake.abort.assert_not_called()

    def test_combined_motion_limits_translation_by_the_selected_wrist(self):
        end = (*END[:5], 33.)
        with m.Arm(home(), self.stop, speed=m.MotionSpeed(200.,30.)) as arm:
            arm.preflight([end, START], home_end=True)
            arm.move(end)
            arm.set_speed(m.MotionSpeed(100.,1.))
            arm.move(START)
        self.assertAlmostEqual(self.fake.moves[0][1],60.)
        self.assertAlmostEqual(self.fake.moves[1][1],2.)

    def test_short_high_speed_move_allows_time_to_accelerate_at_half_rate(self):
        # 250 mm、40 mm/s²，三角形速度曲线在半倍率下需 10 秒。
        target = (250., *START[1:])
        poses = [(5.*t*t if t <= 5 else 250.-5.*(10.-t)**2, *START[1:]) for t in range(1,10)]
        self.fake.trajectory(*(m._Point(q, joints(q)) for q in poses))
        read, clock = self.fake.sample, [0.]
        def sample():
            if self.fake.frames:
                clock[0] += 1.
            point, idle, _ = read()
            return point, idle, .5
        self.fake.sample = sample
        with m.Arm(home(), self.stop, speed=m.MotionSpeed(200.,30.)) as arm:
            arm.preflight([target])
            with patch.object(m,"monotonic",side_effect=lambda:clock[0]), \
                    patch.object(arm._hand_pending,"wait",return_value=False):
                arm.move(target)
        self.assertEqual(clock[0],10.)
        self.assertEqual(self.fake.moves,[(target,200.)])
        self.fake.abort.assert_not_called()

    def test_speed_and_lift_limit(self):
        self.assertEqual((m.MIN_SPEED, m.HORIZONTAL, m.VERTICAL, m.DEFAULT_WRIST), (2., 1000., 10., 5.))
        self.assertEqual(m.MAX_VERTICAL, 30.)
        for value in (2., 8.5, 10., 15., 40., 40.01, 75., 100., 200., 1000.):
            with self.subTest(value=value), m.Arm(home(), self.stop, speed=m.MotionSpeed(value)) as arm:
                route = [END, DOWN, END, START]
                arm.preflight(route, home_end=True)
                for i, p in enumerate(route):
                    self.fake.moves.clear()
                    self.assertEqual(arm.move(p)["actual_position"], list(p))
                    expected = value if i in (0, 3) else 10.
                    self.assertEqual(self.fake.moves, [(p, expected)])

    def test_up_and_down_are_independent_of_horizontal_and_each_other(self):
        with m.Arm(home(), self.stop, speed=m.MotionSpeed(2., 5., 30., 15.)) as arm:
            route = [END, DOWN, END, START]
            arm.preflight(route, home_end=True)
            for pose in route:
                arm.move(pose)
        self.assertEqual(self.fake.moves, [(END,2.),(DOWN,30.),(END,15.),(START,2.)])

    def test_diagonal_honours_each_vertical_direction(self):
        target = (24., START[1], START[2]-18., *START[3:])
        with m.Arm(home(), self.stop, speed=m.MotionSpeed(1000., 5., 6., 30.)) as arm:
            arm.preflight([target, START], home_end=True)
            arm.move(target)
            arm.move(START)
        self.assertEqual(self.fake.moves, [(target,10.),(START,50.)])

    def test_horizontal_speed_defaults_to_ten(self):
        with m.Arm(home(), self.stop) as arm:
            arm.preflight([END])
            arm.move(END)
        self.assertEqual(self.fake.moves, [(END, 10.)])

    def test_horizontal_acceleration_and_deceleration_at_100(self):
        # 模拟 300 mm 的正常直线运动。按 40 mm/s² 各加减速 2.5 秒，中间匀速 0.5 秒。
        target = (300., *START[1:])
        def position(t):
            if t < 2.5:
                return 20.*t*t
            if t <= 3.:
                return 125.+100.*(t-2.5)
            return 300.-20.*(5.5-t)**2
        poses = [(position(i*.02), *START[1:]) for i in range(1, 275)]
        self.fake.trajectory(*(m._Point(q, joints(q)) for q in poses))
        read = self.fake.sample
        clock = [0.]
        def sample():
            if self.fake.frames:
                clock[0] += .02
            point, idle, _ = read()
            return point, idle, 1.
        self.fake.sample = sample
        with m.Arm(home(), self.stop, speed=m.MotionSpeed(100.)) as arm:
            arm.preflight([target])
            with patch.object(m, "monotonic", side_effect=lambda: clock[0]), \
                    patch.object(arm._hand_pending, "wait", return_value=False):
                self.assertEqual(arm.move(target)["actual_position"], list(target))
        self.assertAlmostEqual(clock[0], 5.5)
        self.assertEqual(self.fake.moves, [(target, 100.)])
        self.fake.abort.assert_not_called()

    def test_stop_at_maximum_speed_cancels_remaining_route(self):
        target = (300., *START[1:])
        mid = (150., *START[1:])
        self.fake.trajectory(m._Point(mid, joints(mid)))
        read = self.fake.sample
        def sample():
            point, idle, rate = read()
            if point.pose == mid:
                self.stop.set()
            return point, idle, rate
        self.fake.sample = sample
        with m.Arm(home(), self.stop, speed=m.MotionSpeed(200.,30.)) as arm:
            arm.preflight([target, START], home_end=True)
            with self.assertRaises(InterruptedError):
                arm.move(target)
            self.stop.clear()
            with self.assertRaisesRegex(ValueError, "预检顺序"):
                arm.move(START)
        self.fake.abort.assert_called_once()
        self.assertEqual(self.fake.moves, [(target, 200.)])

    def test_diagonal_limits_vertical_component_in_both_directions(self):
        for dx, dz, speed, expected in ((24., 18., 40., 10.*30./18.),
                                         (24., 18., 12., 12.), (24., 2., 40., 40.),
                                         (24., 18., 100., 10.*30./18.), (24., 2., 100., 100.)):
            end = (dx, START[1], START[2]-dz, *START[3:])
            with self.subTest(dx=dx, dz=dz, speed=speed), m.Arm(home(), self.stop, speed=m.MotionSpeed(speed)) as arm:
                self.fake.moves.clear()
                arm.preflight([end, START], home_end=True)
                arm.move(end)
                arm.move(START)
                self.assertEqual([p for p, _ in self.fake.moves], [end, START])
                for _, actual in self.fake.moves:
                    self.assertAlmostEqual(actual, expected, places=8)
                    self.assertLessEqual(actual*dz/(dx*dx+dz*dz)**.5, 10.+1.e-9)

    def test_multiframe_straight_motion_sends_endpoint_once(self):
        self.assertEqual((m.STEP_MM, m.STEP_DEG), (10., 2.))
        self.fake.inverse = Mock(wraps=self.fake.inverse)
        samples = [(x, *START[1:]) for x in (1., 5., 10., 15., 20., 23.)]
        self.fake.trajectory(*(m._Point(p, joints(p)) for p in samples))
        with m.Arm(home(), self.stop) as arm:
            arm.preflight([END])
            self.assertEqual([c.args[1][0] for c in self.fake.inverse.call_args_list], [8., 16., 24.])
            self.assertFalse(self.fake.moves)
            self.assertEqual(arm.move(END)["actual_position"], list(END))
        self.assertEqual(self.fake.moves, [(END, 10.)])
        self.assertFalse(self.fake.frames)
        self.fake.abort.assert_not_called()

    def check_motion_feedback(self, end, samples, *, rejected=False):
        # 最后保留一帧正确到位反馈，异常时应在读到它之前中止。
        self.fake = self.factory.return_value = Fake()
        self.fake.feedback(*((pose, False) for pose in samples), (end, True))
        with m.Arm(home(), self.stop) as arm:
            arm.preflight([end, START], home_end=True)
            if rejected:
                with self.assertRaisesRegex(RuntimeError, "偏离预检直线|反向运动"):
                    arm.move(end)
                self.assertEqual(self.fake.point.pose, samples[-1])
                self.assertEqual(len(self.fake.frames), 1)
                self.fake.abort.assert_called_once()
                with self.assertRaisesRegex(ValueError, "预检顺序"):
                    arm.move(START)
            else:
                self.assertEqual(arm.move(end)["actual_position"], list(end))
                self.assertFalse(self.fake.frames)
                self.fake.abort.assert_not_called()
        self.assertEqual([pose for pose, _ in self.fake.moves], [end])

    def test_isolated_lateral_drift_recovers_without_replaying_motion(self):
        poses = [(x, 100.+dy, *START[2:]) for x, dy in
                 ((5., 0.), (8., 1.2), (9., 0.), (13., -1.5), (14., 0.))]
        self.check_motion_feedback(END, poses)

    def test_lateral_drift_over_limit_aborts_on_first_frame(self):
        for dy in (1.51, -2.):
            with self.subTest(dy=dy):
                self.check_motion_feedback(END, [(8., 100.+dy, *START[2:])], rejected=True)

    def test_end_overshoot_is_not_a_lateral_disturbance(self):
        self.fake.feedback(((END[0]+1.2, *END[1:]), False), (END, True))
        with m.Arm(home(), self.stop) as arm:
            arm.preflight([END])
            with self.assertRaisesRegex(RuntimeError, "越过路径终点"):
                arm.move(END)
            self.fake.abort.assert_called_once()

    def test_backtracking_uses_furthest_progress_and_requires_next_frame_recovery(self):
        for xs, rejected in (((10., 8.8, 11.), False), ((10., 8.5, 11.), False),
                             ((10., 8.8, 8.9), True), ((10., 8.49), True), ((10., 6.), True)):
            with self.subTest(xs=xs):
                self.check_motion_feedback(END, [(x, *START[1:]) for x in xs], rejected=rejected)

    def test_lateral_drift_then_backtracking_is_not_recovery(self):
        self.check_motion_feedback(END, [(10., *START[1:]), (10., 101.2, *START[2:]),
                                         (8.8, *START[1:])], rejected=True)

    def test_transient_budget_starts_on_drift_and_rechecks_immediately(self):
        self.assertEqual(m.TRANSIENT_SECONDS, .05)
        first = (5., *START[1:])
        away = (10., 101.2, *START[2:])
        for delay, idle in ((.049, False), (.051, False), (.049, True), (.051, True)):
            recovered = END if idle else (11., *START[1:])
            self.fake = self.factory.return_value = Fake()
            self.fake.feedback((first, False), (away, False), (recovered, idle), (END, True))
            read = self.fake.sample
            clock = [0.]
            def sample():
                point, idle, rate = read()
                # 上一帧正常时没有 50 ms 的要求，从出现小偏差才开始计时。
                if point.pose == away:
                    clock[0] = .25
                elif point.pose == recovered:
                    clock[0] = .25 + delay
                return point, idle, rate
            def wait(seconds):
                if seconds > 0:
                    self.assertNotEqual(self.fake.point.pose, away)
                return False
            self.fake.sample = sample
            with self.subTest(delay=delay, idle=idle), m.Arm(home(), self.stop) as arm:
                arm.preflight([END])
                with patch.object(m, "monotonic", side_effect=lambda: clock[0]), \
                        patch.object(arm._hand_pending, "wait", side_effect=wait):
                    if delay < .05:
                        self.assertEqual(arm.move(END)["actual_position"], list(END))
                        self.fake.abort.assert_not_called()
                    else:
                        with self.assertRaisesRegex(RuntimeError, "50 ms"):
                            arm.move(END)
                        self.assertEqual(self.fake.point.pose, recovered)
                        self.fake.abort.assert_called_once()
                self.assertEqual(self.fake.moves, [(END, 10.)])

    def test_dominant_wrist_backtracking_requires_next_frame_recovery(self):
        end = (*START[:5], 15.)
        for yaws, rejected in (((35., 35.6, 34.), False), ((35., 35.6, 35.55), True),
                               ((35., 35.76), True), ((35., 37.), True)):
            with self.subTest(yaws=yaws):
                samples = [(*START[:5], yaw) for yaw in yaws]
                self.check_motion_feedback(end, samples, rejected=rejected)

    def test_small_lateral_error_does_not_hide_joint_or_orientation_error(self):
        mid = (12., 101.2, *START[2:])
        q = joints(mid)
        for problem, message in ((m._Point(mid, (q[0]+18., *q[1:])), "关节偏离"),
                                 (m._Point((*mid[:5], 45.6), q), "偏离预检姿态"),
                                 (m._Point(mid, (*q[:4], -120.01, q[5])), "实测第 5 关节")):
            self.fake = self.factory.return_value = Fake()
            self.fake.trajectory(problem)
            with self.subTest(message=message), m.Arm(home(), self.stop) as arm:
                arm.preflight([END])
                with self.assertRaisesRegex((RuntimeError, ValueError), message):
                    arm.move(END)
                self.assertEqual(self.fake.moves, [(END, 10.)])
                self.fake.abort.assert_called_once()
                self.assertEqual(len(self.fake.frames), 1)

    def test_emergency_after_one_small_drift_aborts_before_recovery(self):
        mid = (12., 101.2, *START[2:])
        self.fake.feedback((mid, False), (END, True))
        read = self.fake.sample
        def sample():
            if self.fake.point.pose == mid:
                raise RuntimeError("模拟急停")
            return read()
        self.fake.sample = sample
        with m.Arm(home(), self.stop) as arm:
            arm.preflight([END])
            with self.assertRaisesRegex(RuntimeError, "模拟急停"):
                arm.move(END)
        self.assertEqual(self.fake.moves, [(END, 10.)])
        self.fake.abort.assert_called_once()
        self.assertEqual(len(self.fake.frames), 1)

    def test_stop_during_network_guard_setup_prevents_motion(self):
        with m.Arm(home(),self.stop) as arm:
            arm.preflight([END])
            self.fake.prepare_motion = self.stop.set
            with self.assertRaises(InterruptedError):
                arm.move(END)
        self.assertFalse(self.fake.moves)

    def test_combined_translation_z_and_yaw_as_one_move(self):
        end = (60.,100.,120.,179.,0.,15.)
        poses = list(m._segments(START,end))
        self.fake.trajectory(*(m._Point(pos,joints(pos)) for pos in poses[:-1]))
        with m.Arm(home(),self.stop,speed=m.MotionSpeed(40.)) as arm:
            arm.preflight([end])
            arm.move(end)
        self.assertEqual(len(self.fake.moves),1)
        self.assertEqual(self.fake.moves[0][0],end)
        self.assertAlmostEqual(self.fake.moves[0][1],m.dist(START[:3],end[:3])/6)
        self.fake.abort.assert_not_called()

    def test_large_tilt_straightens_in_descent_and_reverses_on_return(self):
        origin = (0., 100., 185., 125., 18., 42.)
        hover = (75., 115., 150., 180., 0., 5.)
        record = dict(home(), actual_position=origin, joint_actual_position=joints(origin))
        self.fake.point = m._Point(origin, joints(origin))
        self.fake.inverse = Mock(wraps=self.fake.inverse)
        with m.Arm(record, self.stop, speed=m.MotionSpeed(100.)) as arm:
            arm.preflight([hover, origin], home_end=True)
            samples = [c.args[1] for c in self.fake.inverse.call_args_list]
            split = samples.index(hover)+1
            outward, inward = [origin, *samples[:split]], [hover, *samples[split:]]
            self.assertEqual(len(outward), len(inward))
            distance, angle = m._error(origin, hover)
            # 往返在同一条直线和同一根旋转轴上，不能直接线性插值欧拉角。
            for i, (a, b) in enumerate(zip(outward, reversed(inward))):
                self.assertTrue(m._close(a, b))
                fraction = i/(len(outward)-1)
                self.assertAlmostEqual(m._error(origin, a)[0], fraction*distance, places=6)
                self.assertAlmostEqual(m._error(origin, a)[1], fraction*angle, places=5)
                self.assertAlmostEqual(m._error(a, hover)[1], (1-fraction)*angle, places=5)
            with patch.object(arm._hand_pending, "wait", return_value=False):
                for samples in (outward, inward):
                    self.fake.trajectory(*(m._Point(q, joints(q)) for q in samples[1:-1]))
                    self.assertEqual(arm.move(samples[-1])["actual_position"], list(samples[-1]))
        self.assertEqual([p for p, _ in self.fake.moves], [hover, origin])
        for _, speed in self.fake.moves:
            self.assertLessEqual(speed, 100.)
            self.assertLessEqual(speed*abs(origin[2]-hover[2])/distance, m.VERTICAL+1e-8)
            self.assertAlmostEqual(speed*angle/distance, m.DEFAULT_WRIST, places=6)
        self.fake.abort.assert_not_called()

    def test_pause_during_tilt_rechecks_only_unfinished_path_above_home(self):
        above = (70., 115., 162., 128., 16., 8.)
        route = list(m._segments(START, above))
        stop_index = len(route)//3
        stopped = route[stop_index]
        with m.Arm(home(), self.stop, speed=m.MotionSpeed(40.,17.)) as arm:
            arm.preflight([above, START], home_end=True)
            arm.verify_resume = Mock()
            self.fake.inverse = Mock(wraps=self.fake.inverse)
            read = self.fake.sample
            def sample():
                point, idle, rate = read()
                if not idle and point.pose == route[stop_index-1]:
                    arm.pause_hand("模拟中断")
                return point, idle, rate
            def abort():
                self.fake.frames.clear()
                self.fake.point, self.fake.idle = m._Point(stopped, joints(stopped)), True
                arm.resume_hand()
            def send(target, speed, wrist, *accel):
                self.assertEqual(wrist,17.)
                self.fake.moves.append((target, speed))
                if len(self.fake.moves) == 1:
                    self.fake.frames.append((m._Point(route[stop_index-1], joints(route[stop_index-1])), False))
                    return
                arm.verify_resume.assert_called_once()
                self.assertEqual(self.fake.inverse.call_args_list[0].args[0], joints(stopped))
                remaining = [c.args[1] for c in self.fake.inverse.call_args_list]
                self.assertEqual(remaining[-1], above)
                self.assertGreater(remaining[0][2], stopped[2])
                self.assertGreater(stopped[2], START[2])
                # 模拟反馈仍沿原路径走，不能在恢复时转向另一条姿态路径。
                self.fake.frames.extend((m._Point(q, joints(q)), False) for q in route[stop_index+1:-1])
                self.fake.frames.append((m._Point(target, joints(target)), True))
            self.fake.sample, self.fake.start = sample, send
            self.fake.abort.side_effect = abort
            with patch.object(arm._hand_pending, "wait", return_value=False):
                self.assertEqual(arm.move(above)["actual_position"], list(above))
                self.fake.trajectory()
                self.assertEqual(arm.move(START)["actual_position"], list(START))
        self.assertEqual([q for q, _ in self.fake.moves], [above, above, START])
        self.fake.abort.assert_called_once()

    def test_wrong_wrist_progress_stops_combined_move(self):
        end = (60.,100.,120.,179.,0.,15.)
        missed = (30.,100.,125.,179.,0.,44.)
        self.fake.trajectory(m._Point(missed,joints(missed)))
        with m.Arm(home(),self.stop,speed=m.MotionSpeed(40.)) as arm:
            arm.preflight([end])
            with self.assertRaisesRegex(RuntimeError,"姿态"):
                arm.move(end)
        self.fake.abort.assert_called_once()

    def test_short_move_with_large_turn_uses_wrist_progress(self):
        end = (1., *START[1:5], 15.)
        # 转腕到一半时，工具点比理想值 0.5 mm 仅多了 0.2 mm。
        mid = (.7, *START[1:5], 30.)
        self.fake.trajectory(m._Point(mid, joints(mid)))
        with m.Arm(home(), self.stop) as arm:
            arm.preflight([end])
            self.assertEqual(arm.move(end)["actual_position"], list(end))
        self.assertEqual([p for p, _ in self.fake.moves], [end])
        self.fake.abort.assert_not_called()

    def test_turn_dominant_move_rejects_translation_out_of_sync(self):
        end = (4., *START[1:5], 15.)
        mid = (0., *START[1:5], 30.)
        self.fake.trajectory(m._Point(mid, joints(mid)))
        with m.Arm(home(), self.stop) as arm:
            arm.preflight([end])
            with self.assertRaisesRegex(RuntimeError, "进度不一致"):
                arm.move(end)
        self.fake.abort.assert_called_once()

    def test_retreat_near_limit_never_travels_outward(self):
        start = (*joints(START)[:4],-119.99903,349.)
        away = (*start[:4],-119.36,348.)
        outward = (*start[:4],-119.9991,348.)
        m._check_joints(away,"回位",planned=True,leaving=start)
        for bad in (start,outward,(*start[:4],-120.01,348.)):
            with self.assertRaises(m.Unreachable):
                m._check_joints(bad,"回位",planned=True,leaving=start)
        monitor = m._PathCheck(m._Point(START,start),[m._Point(END,away)])
        with self.assertRaisesRegex(RuntimeError,"靠近软限位"):
            monitor.check(m._Point(START,outward))

    def test_multiframe_wrist_turn_can_exceed_one_joint_step(self):
        turn = (*START[:5], 15.)
        samples = [(*START[:5], yaw) for yaw in (44., 40., 35., 30., 25., 20., 16.)]
        self.fake.trajectory(*(m._Point(p, joints(p)) for p in samples))
        with m.Arm(home(), self.stop, speed=m.MotionSpeed(40.)) as arm:
            arm.preflight([turn])
            self.assertEqual(arm.move(turn)["actual_position"], list(turn))
        self.assertEqual([p for p, _ in self.fake.moves], [turn])
        self.fake.abort.assert_not_called()

    def test_long_move_has_full_distance_timeout_budget(self):
        # 速度 2 mm/s、倍率 0.8，40 mm 需要 25 s，不能沿用 10 mm 的短段超时。
        destination = (40., *START[1:])
        samples = [(float(x), *START[1:]) for x in range(1, 40)]
        self.fake.trajectory(*(m._Point(p, joints(p)) for p in samples))
        times = [0.]
        original = self.fake.sample
        def sample():
            if self.fake.frames:
                times[0] += .625
            return original()
        self.fake.sample = sample
        with m.Arm(home(), self.stop, speed=m.MotionSpeed(2.)) as arm:
            arm.preflight([destination])
            with patch.object(m, "monotonic", side_effect=lambda: times[0]), \
                    patch.object(arm._hand_pending, "wait", return_value=False):
                arm.move(destination)
        self.assertEqual(times[0], 25.)
        self.assertEqual(self.fake.moves, [(destination, 2.)])
        self.fake.abort.assert_not_called()

    def test_aborts_on_intermediate_drift_despite_good_endpoint(self):
        first = (5., *START[1:])
        mid = (11., *START[1:])
        q = joints(mid)
        for problem in (m._Point((11., 102., *mid[2:]), q),
                        m._Point((*mid[:5], 47.), q),
                        m._Point(mid, (q[0]+18., *q[1:])),
                        m._Point(mid, (*q[:5], q[5]-360.))):
            with self.subTest(problem=problem), m.Arm(home(), self.stop) as arm:
                arm.preflight([END, DOWN])
                self.fake.trajectory(m._Point(first, joints(first)), problem)
                with self.assertRaises(RuntimeError):
                    arm.move(END)
                self.assertEqual([p for p, _ in self.fake.moves], [END])
                self.fake.abort.assert_called_once()
                with self.assertRaises(ValueError):
                    arm.move(DOWN)
                self.assertEqual(len(self.fake.moves), 1)
            self.fake = Fake()
            self.factory.return_value = self.fake

    def test_abort_on_j5_measured_overrun(self):
        mid = (12., *START[1:])
        q = list(joints(mid))
        q[4] = -120.001
        self.fake.trajectory(m._Point(mid, q))
        with m.Arm(home(), self.stop) as arm:
            arm.preflight([END])
            with self.assertRaisesRegex(ValueError, "实测第 5 关节"):
                arm.move(END)
        self.fake.abort.assert_called_once()
        self.assertEqual([p for p, _ in self.fake.moves], [END])

    def test_same_place_and_rotation(self):
        turn = START[:5] + (55.,)
        with m.Arm(home(), self.stop) as arm:
            self.fake.inverse = Mock(wraps=self.fake.inverse)
            arm.preflight([START, turn])
            angles = [c.args[1][5] for c in self.fake.inverse.call_args_list]
            self.assertEqual((angles[0], angles[-1]), (45., 55.))
            self.assertGreaterEqual(len(angles), 6)
            self.assertTrue(all(0 < b-a <= 2.+1e-9 for a,b in zip(angles, angles[1:])))
            arm.move(START)
            self.assertFalse(self.fake.moves)
            arm.move(turn)
            self.assertEqual([p for p, _ in self.fake.moves], [turn])

    def test_shortest_rotation(self):
        a, b = (*START[:3], 178., 0., 8.), (*END[:3], -179., 0., 89.)
        path = [a, *m._segments(a, b)]
        self.assertEqual(path[-1], b)
        errors = [m._error(p, q) for p, q in zip(path, path[1:])]
        self.assertLessEqual(max(e[0] for e in errors), m.STEP_MM + 1e-9)
        self.assertLessEqual(max(e[1] for e in errors), m.STEP_DEG + 1e-9)
        self.assertAlmostEqual(sum(e[1] for e in errors), m._error(a, b)[1])

    def test_ik_wrap_blocked_before_any_command(self):
        with m.Arm(home(), self.stop) as arm:
            def bad_joint(q, p):
                j = joints(p)
                return (*j[:5], j[5]-360.) if p == DOWN else j
            self.fake.inverse = bad_joint
            with self.assertRaisesRegex(ValueError, "绕圈"):
                arm.preflight([END, DOWN])
            with self.assertRaises(ValueError):
                arm.move(END)
            self.assertFalse(self.fake.moves)

    def test_software_limits_on_all_six_axes(self):
        self.assertEqual(tuple(m.JOINT_LIMITS), LIMITS)
        for sign in (1., -1.):
            m._check_joints(tuple(sign*x for x in LIMITS), "实测")
        for i, limit in enumerate(LIMITS):
            for bad in (-limit-.01, limit+.01):
                q = list(joints(START))
                q[i] = bad
                with self.subTest(i=i, bad=bad), self.assertRaisesRegex(ValueError, f"±{limit:g}°"):
                    m.Arm(dict(home(), joint_actual_position=q), self.stop)
                self.fake.point = m._Point(START, tuple(q))
                with self.assertRaisesRegex(ValueError, "实测"), m.Arm(home(), self.stop):
                    self.fail("实测关节越界不可启动")
        self.assertFalse(self.fake.moves)

    def test_continuous_ik_also_checks_joint_limit(self):
        with m.Arm(home(), self.stop) as arm:
            beyond = (*START[:5], 56.1)
            with self.assertRaisesRegex(ValueError, "路径逆解第 6 关节"):
                arm.preflight([END, beyond])
            with self.assertRaises(ValueError):
                arm.move(END)
        self.assertFalse(self.fake.moves)

    def test_margin_rejects_both_ends_of_each_planned_axis(self):
        self.assertEqual(m.JOINT_TOL, .75)
        for sign in (1., -1.):
            m._check_joints(tuple(sign*(x-.75) for x in LIMITS), "边界", planned=True)
        for i, limit in enumerate(LIMITS):
            for angle in (-limit+.749, limit-.749):
                q = list(joints(START))
                q[i] = angle
                with self.subTest(axis=i, angle=angle):
                    with self.assertRaisesRegex(ValueError, "限位不足"):
                        m.Arm(dict(home(), joint_actual_position=q), self.stop)
                    with self.assertRaisesRegex(m.Unreachable, "限位不足"):
                        m._check_joints(q, "路径", planned=True)
                    m._check_joints(q, "反馈")

    def test_j5_screening_and_intermediate_guard(self):
        with m.Arm(home(), self.stop) as arm:
            for sign in (1., -1.):
                def with_j5(pose, angle):
                    q = list(joints(pose))
                    q[4] = sign*angle
                    return tuple(q)
                self.fake.inverse = lambda q, p: with_j5(p, 119.25)
                self.assertTrue(arm.can_reach(END))
                self.fake.inverse = lambda q, p: with_j5(p, 119.26)
                self.assertFalse(arm.can_reach(END))
                self.fake.inverse = lambda q, p: with_j5(p, 119.26) if p[0] == 16. else joints(p)
                with self.assertRaisesRegex(m.Unreachable, "第 5 关节.*限位不足"):
                    arm.preflight([END])
                with self.assertRaises(ValueError):
                    arm.move(END)
        self.assertFalse(self.fake.moves)

    def test_margin_protects_screening_and_intermediate_targets(self):
        with m.Arm(home(), self.stop) as arm:
            self.assertFalse(arm.can_reach((*START[:5], 55.73)))
            self.assertTrue(arm.can_reach((*START[:5], 55.25)))
            def limited(q, p):
                return (*joints(p)[:5], 359.73) if p[0] == 8 else joints(p)
            self.fake.inverse = limited
            with self.assertRaisesRegex(m.Unreachable, "限位不足"):
                arm.preflight([END])
            self.assertFalse(self.fake.moves)

    def test_actual_over_limit_during_motion(self):
        with m.Arm(home(), self.stop) as arm:
            arm.preflight([END])
            def over_limit(p, speed, wrist, *accel):
                self.fake.point = m._Point(p, (*joints(p)[:5], 360.1))
            self.fake.start = Mock(side_effect=over_limit)
            with self.assertRaisesRegex(ValueError, "实测第 6 关节"):
                arm.move(END)
        self.fake.start.assert_called_once()
        self.fake.abort.assert_called_once()

    def test_final_home_verifies_six_joints(self):
        wrong = home()
        wrong["joint_actual_position"] = (*joints(START)[:5], -11.)
        self.fake.forward = lambda q: (*[x*10 for x in q[:5]], (q[5]-304.) % 360.)
        with m.Arm(wrong, self.stop) as arm, self.assertRaisesRegex(ValueError, "初始记录"):
            arm.preflight([END, START], home_end=True)
        self.assertFalse(self.fake.moves)

    def test_fk_wrong_frame(self):
        self.fake.forward = lambda q: END
        with self.assertRaisesRegex(RuntimeError, "正解"), m.Arm(home(), self.stop):
            self.fail("不应启动")
        self.fake.close.assert_called_once()

    def test_moved_after_plan(self):
        with m.Arm(home(), self.stop) as arm:
            arm.preflight([END])
            self.fake.point = m._Point(DOWN, joints(DOWN))
            with self.assertRaisesRegex(RuntimeError, "路径起点"):
                arm.move(END)
        self.assertFalse(self.fake.moves)

    def test_stop_before_move(self):
        with m.Arm(home(), self.stop) as arm:
            arm.preflight([END])
            self.stop.set()
            with self.assertRaises(InterruptedError):
                arm.move(END)
        self.assertFalse(self.fake.moves)
        self.fake.abort.assert_not_called()

    def test_can_reach_is_not_a_motion_or_a_new_plan(self):
        with m.Arm(home(), self.stop) as arm:
            arm.preflight([END])
            self.assertTrue(arm.can_reach(DOWN))
            self.assertFalse(arm.can_reach((*START[:5], 57.)))
            self.assertFalse(self.fake.moves)
            with patch.object(self.fake, "inverse", side_effect=m.Unreachable("无逆解")):
                self.assertFalse(arm.can_reach(END))
            with patch.object(self.fake, "inverse", side_effect=ConnectionError("连接错误")):
                with self.assertRaisesRegex(ConnectionError, "连接错误"):
                    arm.can_reach(END)
            self.assertEqual(arm.move(END)["actual_position"], list(END))

    def test_no_subdivision_for_failure_or_joint_limit(self):
        with m.Arm(home(), self.stop) as arm:
            for error in [m.Unreachable("无逆解"), ConnectionError("设备中断")]:
                with patch.object(self.fake, "inverse", side_effect=error) as inv:
                    with self.assertRaises(type(error)):
                        arm.preflight([END])
                    inv.assert_called_once()
            with patch.object(self.fake, "inverse", return_value=(0.,)*5 + (361.,)) as inv:
                with self.assertRaisesRegex(m.Unreachable, "第 6 关节"):
                    arm.preflight([END])
                inv.assert_called_once()
        self.assertFalse(self.fake.moves)

    def test_subdivision_preserves_axis_and_endpoints(self):
        def stretched(p):
            return (2.*p[0], *joints(p)[1:])
        forward = self.fake.forward
        self.fake.forward = lambda q: (q[0]/2, *forward(q)[1:])
        self.fake.inverse = Mock(side_effect=lambda q, p: stretched(p))
        def move(p, speed, wrist, *accel):
            self.fake.moves.append((p, speed))
            self.fake.point = m._Point(p, stretched(p))
        self.fake.start = move
        with m.Arm(home(), self.stop) as arm:
            arm.preflight([END, START], home_end=True)
            # 首次逆解跨度过大时，预检仍会递归二分并复核中间点。
            samples = [c.args[1][0] for c in self.fake.inverse.call_args_list]
            self.assertTrue({4., 8., 12., 16., 20., 24.}.issubset(samples))
            self.assertFalse(self.fake.moves)
            arm.move(END)
            arm.move(START)
        self.assertEqual([p for p, _ in self.fake.moves], [END, START])

    def test_subdivision_stops_at_minimum_distance(self):
        with m.Arm(home(), self.stop) as arm:
            self.fake.inverse = Mock(side_effect=lambda q, p: (11., *q[1:]))
            with self.assertRaisesRegex(m.Unreachable, "翻腕"):
                arm.preflight([END])
        self.assertEqual([c.args[1][0] for c in self.fake.inverse.call_args_list],
                         [8., 4., 2., 1.])
        self.assertFalse(self.fake.moves)

    def test_orientation_subdivision_has_lower_bound(self):
        with m.Arm(home(), self.stop) as arm:
            self.fake.inverse = Mock(side_effect=lambda q, p: (11., *q[1:]))
            with self.assertRaisesRegex(m.Unreachable, "翻腕"):
                arm.preflight([(*START[:5], 46.8)])
        self.assertEqual([round(c.args[1][5]-45., 3) for c in self.fake.inverse.call_args_list],
                         [1.8, .9, .45, .225])
        self.assertFalse(self.fake.moves)

    def test_hand_worker_only_signals_task_thread(self):
        with m.Arm(home(), self.stop) as arm:
            arm.preflight([END])
            calls = []
            arm.verify_resume = lambda: calls.append(get_ident())
            worker = Thread(target=lambda: (arm.pause_hand("中断"), arm.resume_hand()))
            worker.start()
            worker.join(1)
            self.assertFalse(worker.is_alive())
            self.assertFalse(calls)
            arm.move(END)
            self.assertEqual(calls, [get_ident()])
        self.fake.abort.assert_not_called()

    def test_hand_pause_mid_segment_only_resumes_remaining_distance(self):
        with m.Arm(home(), self.stop) as arm:
            arm.preflight([END])
            verify = Mock()
            arm.verify_resume = verify
            started = self.fake.start
            stopped = (3., *START[1:])
            self.fake.inverse = Mock(wraps=self.fake.inverse)
            def move(p, speed, wrist, *accel):
                if not self.fake.moves:
                    self.fake.moves.append((p, speed))
                    self.fake.point = m._Point(stopped, joints(stopped))
                    arm.pause_hand("失联")
                    arm.resume_hand()
                else:
                    verify.assert_called_once()
                    started(p, speed, wrist, *accel)
            self.fake.start = move
            arm.move(END)
        self.assertEqual([p for p, _ in self.fake.moves], [END, END])
        self.assertEqual(self.fake.inverse.call_args_list[0].args[0], joints(stopped))
        self.fake.abort.assert_called_once()
        verify.assert_called_once()

    def test_pause_after_arrival_does_not_replay(self):
        with m.Arm(home(), self.stop) as arm:
            arm.preflight([END])
            arm.verify_resume = Mock()
            started = self.fake.start
            def arrive(p, speed, wrist, *accel):
                started(p, speed, wrist, *accel)
                arm.pause_hand()
                arm.resume_hand()
            self.fake.start = arrive
            arm.move(END)
        self.assertEqual([p for p, _ in self.fake.moves], [END])
        arm.verify_resume.assert_called_once()
        self.fake.abort.assert_not_called()

    def test_mid_motion_pause_checks_the_actual_stop_point(self):
        seen, stopped = (9., *START[1:]), (10., *START[1:])
        with m.Arm(home(), self.stop) as arm:
            arm.preflight([END])
            arm.verify_resume = Mock()
            read, start = self.fake.sample, self.fake.start
            def sample():
                point, idle, rate = read()
                if not idle and point.pose == seen:
                    arm.pause_hand("模拟中断")
                return point, idle, rate
            def abort():
                self.fake.frames.clear()
                self.fake.idle = True
                self.fake.point = m._Point(stopped, joints(stopped))
                arm.resume_hand()
            def move(p, speed, wrist, *accel):
                if self.fake.moves:
                    arm.verify_resume.assert_called_once()
                    self.assertEqual(self.fake.point.pose, stopped)
                    start(p, speed, wrist, *accel)
                else:
                    self.fake.moves.append((p, speed))
                    self.fake.frames.append((m._Point(seen, joints(seen)), False))
            self.fake.sample, self.fake.start = sample, move
            self.fake.abort.side_effect = abort
            self.assertEqual(arm.move(END)["actual_position"], list(END))
            self.fake.abort.assert_called_once()
            self.assertEqual([p for p, _ in self.fake.moves], [END, END])

    def test_pause_waits_for_idle_and_rejects_drift(self):
        with m.Arm(home(), self.stop) as arm:
            arm.preflight([END])
            def send(p, speed, wrist, *accel):
                self.fake.moves.append((p, speed))
                arm.pause_hand("失联")
            def recover():
                p = (3., 103., *START[2:])
                self.fake.point = m._Point(p, joints(p))
                arm.resume_hand()
            self.fake.start = send
            self.fake.abort.side_effect = recover
            with self.assertRaises(RuntimeError):
                arm.move(END)
            self.assertEqual(len(self.fake.moves), 1)

    def test_pause_requires_same_ik_branch(self):
        with m.Arm(home(), self.stop) as arm:
            arm.preflight([END])
            def send(p, speed, wrist, *accel):
                self.fake.moves.append((p, speed))
                arm.pause_hand()
                arm.resume_hand()
            self.fake.start = send
            self.fake.inverse = lambda q, p: (*q[:5], q[5]-360)
            with self.assertRaisesRegex(RuntimeError, "恢复时逆解"):
                arm.move(END)
            self.assertEqual(len(self.fake.moves), 1)

    def test_pause_timeout_and_cancel(self):
        with m.Arm(home(), self.stop) as arm:
            with patch.object(m, "monotonic", side_effect=[2., 12.]):
                arm.pause_hand("等待反馈")
                arm.pause_hand("重复请求")
                with self.assertRaisesRegex(TimeoutError, "等待反馈.*10 秒"):
                    arm.wait_hand()
        with m.Arm(home(), self.stop) as arm:
            arm.pause_hand("失联")
            self.stop.set()
            with self.assertRaises(InterruptedError):
                arm.wait_hand()
        self.assertFalse(self.fake.moves)

    def test_hand_recovers_just_before_ten_seconds_and_rechecks(self):
        with m.Arm(home(), self.stop) as arm:
            arm.verify_resume = Mock()
            with patch.object(m, "monotonic", side_effect=[0., 9.99]):
                arm.pause_hand()
                arm.resume_hand()
                arm.wait_hand()
            arm.verify_resume.assert_called_once()
        self.assertFalse(self.fake.moves)

    def test_resume_too_late_fails_even_if_event_is_cleared(self):
        with m.Arm(home(), self.stop) as arm:
            arm.preflight([END])
            with patch.object(m, "monotonic", side_effect=[0., 10.01]):
                arm.pause_hand()
                arm.resume_hand()
                with self.assertRaises(TimeoutError):
                    arm.move(END)
        self.assertFalse(self.fake.moves)

    def test_pause_recheck_and_real_failure_keep_error(self):
        with m.Arm(home(), self.stop) as arm:
            arm.preflight([END])
            arm.verify_resume = Mock(side_effect=ValueError("画面已变更"))
            arm.pause_hand()
            arm.resume_hand()
            with self.assertRaisesRegex(ValueError, "画面已变更"):
                arm.move(END)
        self.assertFalse(self.fake.moves)
        with m.Arm(home(), self.stop) as arm:
            arm.preflight([END])
            def fail(p, speed, wrist, *accel):
                arm.pause_hand()
                raise RuntimeError("控制器报警")
            self.fake.start = fail
            self.fake.abort.side_effect = RuntimeError("未确认")
            with self.assertRaisesRegex(RuntimeError, "控制器报警.*未确认"):
                arm.move(END)

    def test_stop_mid_move(self):
        with m.Arm(home(), self.stop) as arm:
            arm.preflight([END])
            self.fake.start = Mock(side_effect=lambda p, s, wrist, *accel: self.stop.set())
            with self.assertRaises(InterruptedError):
                arm.move(END)
        self.fake.start.assert_called_once()
        self.fake.abort.assert_called_once()

    def test_comm_error_during_command(self):
        with m.Arm(home(), self.stop) as arm:
            arm.preflight([END])
            self.fake.start = Mock(side_effect=ConnectionError)
            self.fake.abort.side_effect = TimeoutError
            with self.assertRaisesRegex(RuntimeError, "现场急停"):
                arm.move(END)
        self.fake.start.assert_called_once()
        self.fake.abort.assert_called_once()

    def test_off_segment_stops_without_continuing(self):
        with m.Arm(home(), self.stop) as arm:
            arm.preflight([END])
            def wrong_direction(p, speed, wrist, *accel):
                self.fake.idle = False
                q = (1., 103., *START[2:])
                self.fake.point = m._Point(q, joints(q))
            self.fake.start = Mock(side_effect=wrong_direction)
            with self.assertRaises(RuntimeError):
                arm.move(END)
        self.fake.start.assert_called_once()
        self.fake.abort.assert_called_once()

    def test_arrival_within_feedback_tolerances_after_clear_displacement(self):
        # 起点远离目标，即便漏采忙碌帧，空闲时差 0.8 mm、0.4° 仍可验收。
        actual = (23.2, *END[1:5], 44.6)
        target = m._Point(END, joints(END))
        self.assertFalse(self.fake.point.measured_at(target))
        self.assertFalse(m._Point(actual, joints(actual)).matches(target))
        self.fake.feedback((actual, True))
        with m.Arm(home(), self.stop) as arm:
            arm.preflight([END])
            self.assertEqual(arm.move(END)["actual_position"], list(actual))
        self.assertEqual([p for p, _ in self.fake.moves], [END])
        self.fake.abort.assert_not_called()

    def test_idle_waits_for_delayed_pose_then_accepts_small_arrival_errors(self):
        self.assertEqual(m.SETTLE_SECONDS, .6)
        near = (22., *END[1:])
        actual = (23.2, *END[1:5], 44.6)
        self.assertFalse(self.fake.point.measured_at(m._Point(END, joints(END))))
        # 空闲标志先到，位置反馈迟 0.5 秒。实测离目标 0.8 mm、0.4°。
        self.fake.feedback((near, False), *([(near, True)] * 4), (actual, True))
        with m.Arm(home(), self.stop) as arm:
            arm.preflight([END])
            with patch.object(m, "monotonic", side_effect=count(0., .125)), \
                    patch.object(arm._hand_pending, "wait", return_value=False):
                result = arm.move(END)
        self.assertEqual(result["actual_position"], list(actual))
        self.assertEqual(result["joint_actual_position"], list(joints(actual)))
        self.assertEqual([p for p, _ in self.fake.moves], [END])
        self.fake.abort.assert_not_called()

    def test_idle_wrong_endpoint_is_not_success(self):
        stopped = (22., *END[1:])
        self.fake.feedback((stopped, False), (stopped, True))
        with m.Arm(home(), self.stop) as arm:
            arm.preflight([END, DOWN])
            with patch.object(m, "monotonic", side_effect=count(0., .125)), \
                    patch.object(arm._hand_pending, "wait", return_value=False) as wait:
                with self.assertRaisesRegex(RuntimeError, r"未到目标.*位置差 2\.00 mm.*姿态差 0\.00°.*关节差 0\.20°"):
                    arm.move(END)
            self.assertGreaterEqual(wait.call_count, 5)
            with self.assertRaisesRegex(ValueError, "预检顺序"):
                arm.move(DOWN)
        self.assertEqual([p for p, _ in self.fake.moves], [END])
        self.fake.abort.assert_not_called()

    def test_feedback_returning_to_busy_resets_settle_timer(self):
        near = (22., *END[1:])
        self.fake.feedback((near, False), (near, True), (near, True), (near, False),
                           (near, True), (near, True), (END, True))
        with m.Arm(home(), self.stop) as arm:
            arm.preflight([END])
            with patch.object(m, "monotonic", side_effect=count(0., .25)), \
                    patch.object(arm._hand_pending, "wait", return_value=False):
                self.assertEqual(arm.move(END)["actual_position"], list(END))
        self.assertEqual([p for p, _ in self.fake.moves], [END])
        self.fake.abort.assert_not_called()

    def test_feedback_delay_never_suppresses_path_protection(self):
        near = (22., *END[1:])
        over = (*END[:2], END[2]+m.FEEDBACK_MM+.01, *END[3:])
        self.fake.feedback((near, False), (near, True), (over, True), (END, True))
        with m.Arm(home(), self.stop) as arm:
            arm.preflight([END])
            with self.assertRaisesRegex(RuntimeError, "偏离预检直线"):
                arm.move(END)
        self.fake.abort.assert_called_once()

    def test_old_idle_frame_does_not_complete_submillimeter_command(self):
        tiny = (.8, *START[1:])
        self.fake.feedback((START, True))
        with m.Arm(home(), self.stop) as arm:
            arm.preflight([tiny, END])
            with patch.object(m, "monotonic", side_effect=count(0., .125)), \
                    patch.object(arm._hand_pending, "wait", return_value=False):
                with self.assertRaises((RuntimeError, TimeoutError)):
                    arm.move(tiny)
            with self.assertRaisesRegex(ValueError, "预检顺序"):
                arm.move(END)
        self.assertEqual([p for p, _ in self.fake.moves], [tiny])

    def test_small_move_accepts_new_exact_target_without_busy_frame(self):
        tiny = (.8, *START[1:])
        self.fake.feedback((START, True), (tiny, True))
        with m.Arm(home(), self.stop) as arm:
            arm.preflight([tiny])
            self.assertEqual(arm.move(tiny)["actual_position"], list(tiny))
        self.assertEqual([p for p, _ in self.fake.moves], [tiny])
        self.fake.abort.assert_not_called()

    def test_position_alone_cannot_confirm_completion_while_busy(self):
        self.fake.feedback((END, False))
        with m.Arm(home(), self.stop) as arm:
            arm.preflight([END, DOWN])
            with patch.object(m, "monotonic", side_effect=count(0., .25)), \
                    patch.object(arm._hand_pending, "wait", return_value=False):
                with self.assertRaises(TimeoutError):
                    arm.move(END)
            with self.assertRaisesRegex(ValueError, "预检顺序"):
                arm.move(DOWN)
        self.assertEqual([p for p, _ in self.fake.moves], [END])
        self.fake.abort.assert_called_once()

    def test_motion_timeout(self):
        with m.Arm(home(), self.stop) as arm:
            arm.preflight([END])
            self.fake.start = Mock()
            with patch.object(m, "monotonic", side_effect=count(0., 60.)), self.assertRaises(TimeoutError):
                arm.move(END)
        self.fake.abort.assert_called_once()


class TestControllerConfig(_Offline):
    def test_no_address_stops_before_loading_sdk(self):
        with patch("heights.CONTROLLER", ("", 10000)), patch.object(m, "_library") as load:
            with self.assertRaisesRegex(ValueError, "JAKA_IP"):
                m._Controller((2, 1))
            load.assert_not_called()


class TestSDK(_Offline):
    def setUp(self):
        super().setUp()
        self.enterContext(patch("heights.CONTROLLER", ("192.0.2.1", 10000)))

    def sdk(self):
        dll = Mock()
        dll.create_handler.return_value = dll.destory_handler.return_value = 0
        dll.set_network_exception_handle.return_value = dll.linear_move_extend_ori.return_value = 0
        self.status = m._Status(0, b"", 1, 1)
        def sample(_handle, output):
            for name, _ in m._Status._fields_:
                setattr(output._obj, name, getattr(self.status, name))
            return 0
        dll.get_robot_status_simple.side_effect = sample
        return patch.object(m, "_library", return_value=dll)

    def standby(self):
        lib = self.enterContext(self.sdk())
        state = m._Point(START, joints(START)), True, .8
        self.pose = self.enterContext(patch.object(m._Controller, "sample", return_value=state))
        self.enterContext(patch.object(m._Controller, "forward", return_value=START))
        self.shared = m.ArmConnection()
        self.addCleanup(self.shared.close)
        return lib.return_value

    def test_standby_reuses_watchdog_across_sessions_without_motion(self):
        dll = self.standby()
        self.assertFalse(self.shared.prepared())
        with m.Arm(home(), Event(), connection=self.shared) as arm:
            self.assertFalse(arm.watchdog_ready)
            self.assertTrue(arm.prepare_standby())
            self.assertEqual(self.pose.call_count, 3)
            self.assertEqual(self.receive.call_count, 2)
            self.assertTrue(self.shared.prepared())
            self.assertTrue(arm.watchdog_ready)
            self.assertEqual(self.pose.call_count, 3)
            self.assertEqual(self.receive.call_count, 2)
        self.assertFalse(arm.watchdog_ready)
        self.assertTrue(self.shared.prepared())
        self.state["task_mode"] = 2
        with m.Arm(home(), Event(), connection=self.shared) as arm:
            self.assertFalse(arm.prepare_standby())
            self.assertEqual(self.receive.call_count, 3)
            self.assertEqual(self.pose.call_count, 6)
            self.state["emergency_stop"] = 1
            with self.assertRaisesRegex(RuntimeError, "状态"):
                arm.prepare_standby()
        dll.set_network_exception_handle.assert_called_once()
        dll.linear_move_extend_ori.assert_not_called()
        self.shared.close()
        self.assertFalse(self.shared.prepared())

    def test_fresh_standby_blocks_automatic_and_nonstationary_arm(self):
        dll = self.standby()
        with m.Arm(home(), Event(), connection=self.shared) as arm:
            self.state["task_mode"] = 2
            with self.assertRaisesRegex(RuntimeError, "自动空闲"):
                arm.prepare_standby()
            self.state["task_mode"] = 1
            self.pose.return_value = (m._Point(START, joints(START)), False, .8)
            with self.assertRaisesRegex(RuntimeError, "未停稳"):
                arm.prepare_standby()
        self.assertFalse(self.shared.prepared())
        dll.set_network_exception_handle.assert_not_called()
        dll.linear_move_extend_ori.assert_not_called()

    def test_standby_fault_invalidates_and_rearms_new_connection(self):
        dll = self.standby()
        dll.set_network_exception_handle.side_effect = [-2, 0, 0]
        with self.assertRaisesRegex(RuntimeError, "失败"):
            with m.Arm(home(), Event(), connection=self.shared) as arm:
                arm.prepare_standby()
        self.assertFalse(self.shared.prepared())
        with m.Arm(home(), Event(), connection=self.shared) as arm:
            self.assertTrue(arm.prepare_standby())
            arm._driver.valid = False
            self.assertFalse(self.shared.prepared())
            self.assertFalse(arm.watchdog_ready)
        with m.Arm(home(), Event(), connection=self.shared) as arm:
            self.assertTrue(arm.prepare_standby())
        self.assertEqual(dll.set_network_exception_handle.call_count, 3)
        dll.linear_move_extend_ori.assert_not_called()

    def test_abort_waits_for_idle_and_empty_queues(self):
        with self.sdk() as lib, patch.object(m, "sleep"):
            dll = lib.return_value
            dll.motion_abort.return_value = 0
            driver = m._Controller((2, 1))
            driver.start(END, 100.)
            driver._read = Mock(side_effect=[m._Motion(inpos=0), m._Motion(inpos=1, queue=1),
                                             m._Motion(inpos=1, active_queue=1), m._Motion(inpos=1)])
            driver.abort()
            dll.motion_abort.assert_called_once()
            self.assertEqual(driver._read.call_count, 4)
            dll.linear_move_extend_ori.assert_called_once()

    def test_abort_does_not_assume_stationary_after_two_seconds(self):
        with self.sdk() as lib, patch.object(m, "sleep"):
            dll = lib.return_value
            dll.motion_abort.return_value = 0
            driver = m._Controller((2, 1))
            driver.start(END, 100.)
            driver._read = Mock(return_value=m._Motion(inpos=0))
            with patch.object(m, "monotonic", side_effect=[0., 0., 1.99, 2.]):
                with self.assertRaisesRegex(RuntimeError, "未收到机械臂停止反馈"):
                    driver.abort()
            self.assertEqual(driver._read.call_count, 2)
            dll.motion_abort.assert_called_once()
            dll.linear_move_extend_ori.assert_called_once()

    def test_network_exception_handler_signature(self):
        with patch.object(m.C, "CDLL") as loader:
            dll = m._library()
            self.assertIs(dll, loader.return_value)
            self.assertEqual(list(dll.set_network_exception_handle.argtypes),
                             [C.POINTER(C.c_int), C.c_float, C.c_int])
            self.assertIs(dll.set_network_exception_handle.restype, C.c_int)

    def test_watchdog_once_before_first_move(self):
        with self.sdk() as lib:
            dll = lib.return_value
            driver = m._Controller((2, 1))
            dll.set_network_exception_handle.assert_not_called()
            def register(*args):
                self.receive.assert_called()
                return 0
            dll.set_network_exception_handle.side_effect = register
            driver.start(END, 100.)
            self.state["task_mode"] = 2
            driver.start(START, 100.)
            names = [c[0] for c in dll.method_calls]
            dll.set_network_exception_handle.assert_called_once()
            self.assertEqual(names.count("linear_move_extend_ori"), 2)
            before_move = names[names.index("set_network_exception_handle")+1:
                                names.index("linear_move_extend_ori")]
            self.assertIn("get_robot_status_simple", before_move)
            handle, timeout, mode = dll.set_network_exception_handle.call_args.args
            self.assertIs(handle._obj, driver.handle)
            self.assertEqual((timeout, mode), (500., 2))

    def test_new_auto_idle_connection_must_not_set_network_policy(self):
        self.state["task_mode"] = 2
        with self.sdk() as lib:
            driver = m._Controller((2, 1))
            with self.assertRaisesRegex(RuntimeError, "自动空闲"):
                driver.start(END, 10.)
            self.receive.assert_called()
            self.assertFalse(driver.watchdog)
            lib.return_value.set_network_exception_handle.assert_not_called()
            lib.return_value.linear_move_extend_ori.assert_not_called()
            lib.return_value.motion_abort.assert_not_called()

    def test_manual_then_automatic_sessions_share_the_successful_watchdog(self):
        with self.sdk() as lib:
            dll = lib.return_value
            connection = m.ArmConnection()
            try:
                first = connection.acquire((2, 1))
                try:
                    first.start(END, 10.)
                finally:
                    connection.release()
                dll.destory_handler.assert_not_called()
                self.state["task_mode"] = 2
                second = connection.acquire((2, 1))
                try:
                    self.assertIs(first, second)
                    second.start(START, 10.)
                finally:
                    connection.release()
            finally:
                connection.close()
            dll.create_handler.assert_called_once()
            dll.set_network_exception_handle.assert_called_once()
            self.assertEqual(dll.linear_move_extend_ori.call_count, 2)
            dll.destory_handler.assert_called_once()

    def test_watchdog_ack_then_controller_alarm_blocks_every_move(self):
        with self.sdk() as lib:
            dll = lib.return_value
            def register(*args):
                # 模拟 SDK 已回复成功，但控制器随后报告模式拒绝。
                self.status = m._Status(0x0F0003, b"ON_AUTO_IDLE UNKNOWN", 1, 1)
                return 0
            dll.set_network_exception_handle.side_effect = register
            driver = m._Controller((2, 1))
            with self.assertRaisesRegex(RuntimeError, "(?i)0x0*F0003"):
                driver.start(END, 10.)
            self.assertFalse(driver.watchdog)
            self.assertFalse(driver.valid)
            with self.assertRaises(RuntimeError):
                driver.start(END, 10.)
            dll.set_network_exception_handle.assert_called_once()
            dll.get_robot_status_simple.assert_called()
            dll.linear_move_extend_ori.assert_not_called()
            dll.motion_abort.assert_not_called()

    def test_delayed_mode_alarm_invalidates_previously_ready_connection(self):
        with self.sdk() as lib:
            dll = lib.return_value
            driver = m._Controller((2, 1))
            driver.prepare_motion()
            self.assertTrue(driver.valid)
            self.assertTrue(driver.watchdog)
            self.status = m._Status(0x0F0003, b"ON_AUTO_IDLE UNKNOWN", 1, 1)
            with self.assertRaisesRegex(RuntimeError, "(?i)0x0*F0003"):
                driver.sample()
            self.assertFalse(driver.valid)
            with self.assertRaises(RuntimeError):
                driver.start(END, 10.)
            dll.set_network_exception_handle.assert_called_once()
            dll.linear_move_extend_ori.assert_not_called()

    def test_invalid_idle_status_never_configures_or_moves(self):
        with self.sdk() as lib:
            for key, value in (("task_mode", 0), ("interp_state", 1), ("inpos", False),
                               ("errcode", "0x0F0003"), ("enabled", False), ("paused", True),
                               ("current_tool_id", 0), ("current_user_id", 0),
                               ("curr_tcp_trans_vel", 1.), ("protective_stop", 1)):
                with self.subTest(field=key), patch.dict(self.state, {key:value}):
                    driver = m._Controller((2, 1))
                    with self.assertRaises(RuntimeError):
                        driver.start(END, 10.)
            lib.return_value.set_network_exception_handle.assert_not_called()
            lib.return_value.linear_move_extend_ori.assert_not_called()

    def test_watchdog_setup_failure_blocks_motion(self):
        with self.sdk() as lib:
            dll = lib.return_value
            dll.create_handler.return_value = 0
            dll.set_network_exception_handle.return_value = -21
            driver = m._Controller((2, 1))
            with self.assertRaises(RuntimeError):
                driver.start(END, 10.)
            dll.set_network_exception_handle.assert_called_once()
            dll.linear_move_extend_ori.assert_not_called()

    def test_j5_controller_alarm_names_joint(self):
        with self.sdk() as lib:
            dll = lib.return_value
            dll.create_handler.return_value = 0
            driver = m._Controller((2, 1))
            driver._read = Mock(return_value=m._Status(0x40034, b"", 1, 1))
            with self.assertRaisesRegex(RuntimeError, "(?i)0x0*40034") as exc:
                driver.sample()
            self.assertRegex(str(exc.exception), r"J5|第\s*5\s*关节|关节\s*5")
            driver._read.assert_called_once()
            dll.linear_move_extend_ori.assert_not_called()

    def test_inverse_error_code_is_specific(self):
        with self.sdk() as lib:
            lib.return_value.create_handler.return_value = 0
            driver = m._Controller((2, 1))
            lib.return_value.kine_inverse.return_value = -4
            with self.assertRaisesRegex(m.Unreachable, "-4"):
                driver.inverse(joints(START), END)
            lib.return_value.kine_inverse.return_value = -22
            with self.assertRaisesRegex(RuntimeError, "-22"):
                driver.inverse(joints(START), END)
            lib.return_value.kine_forward.return_value = -4
            with self.assertRaisesRegex(RuntimeError, "-4"):
                driver.forward(joints(START))

    def test_layout_and_arguments(self):
        self.assertEqual([C.sizeof(t) for t in [m._Vector, m._Status, m._Motion]], [48, 212, 44])
        with self.sdk() as lib:
            dll = lib.return_value
            dll.create_handler.return_value = dll.linear_move_extend_ori.return_value = 0
            dll.set_network_exception_handle.return_value = 0
            drive = m._Controller((2, 1))
            drive.start(END, 100.)
            args = dll.linear_move_extend_ori.call_args.args
            self.assertEqual(args[1]._obj.v[:3], list(END[:3]))
            self.assertEqual(args[1]._obj.v[3:], list(map(radians, END[3:])))
            self.assertEqual(args[2:], (0, 0, 100., 40., 0., None, radians(5.), radians(10.)))
            drive.start(END, 200., 30.)
            args = dll.linear_move_extend_ori.call_args.args
            self.assertEqual(args[2:], (0, 0, 200., 40., 0., None, radians(30.), radians(10.)))
            drive.start(END, 100., 25., 1000., 360.)
            args = dll.linear_move_extend_ori.call_args.args
            self.assertEqual(args[2:], (0, 0, 100., 1000., 0., None, radians(25.), radians(360.)))
            dll.linear_move_extend_ori.return_value = -21
            with self.assertRaisesRegex(RuntimeError, "-21"):
                drive.start(END, 10.)

    def test_frame_queue_and_protection(self):
        with self.sdk() as lib:
            lib.return_value.create_handler.return_value = 0
            driver = m._Controller((2, 1))
            data = dict(get_robot_status_simple=m._Status(0, b"", 1, 1),
                        get_motion_status=m._Motion(inpos=1), get_program_state=C.c_int(0),
                        is_in_drag_mode=C.c_int(0), get_rapidrate=C.c_double(.6),
                        get_tool_id=C.c_int(2), get_user_frame_id=C.c_int(1),
                        get_actual_tcp_position=m._Vector.pack(START, 3),
                        get_actual_joint_position=m._Vector.pack(joints(START)))
            driver._read = lambda name, t: data[name]
            self.assertTrue(driver.sample()[1])
            for key in ("queue", "active_queue"):
                data["get_motion_status"] = m._Motion(inpos=1, **{key: 1})
                self.assertFalse(driver.sample()[1])
            for key in ("paused", "isOnLimit", "isInEstop", "isInCollision"):
                data["get_motion_status"] = m._Motion(**{key: 1})
                with self.assertRaises(RuntimeError):
                    driver.sample()
            data["get_motion_status"] = m._Motion(inpos=1)
            for key in ("get_tool_id", "get_user_frame_id", "get_program_state", "is_in_drag_mode"):
                with patch.dict(data, {key: C.c_int(3)}), self.assertRaises(RuntimeError):
                    driver.sample()


if __name__ == "__main__":
    unittest.main()
