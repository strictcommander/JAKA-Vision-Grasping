"""离线检查抓放与回位。机械臂、手、相机、操作员和文件读取均被隔离。"""

from copy import deepcopy
import json
from math import cos, hypot, isfinite, radians, sin
from pathlib import Path
from threading import Event
from types import SimpleNamespace as Item
import unittest
from unittest.mock import ANY, MagicMock, Mock, patch

import pick_task as p


EXPECTED_LOWER_MM = {"baseball": 5., "tennis": 5., "pingpong": 0.}


def expected_right(name, cell):
    if name == "baseball":
        return 20. if cell in (3, 6, 9) else 10.
    return 5.


def home_record():
    rows = [dict(actual_position=[-130., 430., 136., 180., 0., 0.],
                 joint_actual_position=[-140., -7., -65., -3., -107., 349.],
                 current_tool_id=2, current_user_id=1,
                 recorded_at=f"2026-12-24T21:45:0{i}+08:00") for i in range(5)]
    return dict(schema_version=1, controller_ip=p.CONTROLLER[0],
                pose_units=["mm"]*3 + ["deg"]*3, joint_units="deg", samples=rows, **deepcopy(rows[-1]))


def detection(xy=(55., 75.), *, stable=True, inside=True, cell=5):
    return Item(table_xy=xy, arm_xy=(42., 178.), stable=stable, inside=inside, cell=cell)


def scene(name="baseball", *, at=100., issues=(), **kwargs):
    return Item(at=at, issues=issues, balls={name: detection(**kwargs)} if name else {})


class RecordTest(unittest.TestCase):
    def test_home_latest_and_uncorrupted(self):
        early = Path("初始位置_20261224_214100_123456.json")
        latest = Path("初始位置_20261224_214400_123456.json")
        extra = Path("初始位置_20261224_214400_123456_backup.json")
        h = home_record()
        with patch.object(Path, "glob", return_value=[latest, early, extra]), \
                patch.object(Path, "read_text", autospec=True, return_value=json.dumps(h)) as read:
            self.assertEqual(p.load_home("模拟结果"), h)
            read.assert_called_once_with(latest, encoding="utf-8")
            read.return_value = "坏数据"
            with self.assertRaises(ValueError):
                p.load_home("模拟结果")
            self.assertEqual(read.call_count, 2)

    def test_inconsistent_or_unstable_home(self):
        for change in (lambda h: h.update(controller_ip="invalid"),
                       lambda h: h["samples"][0]["joint_actual_position"].__setitem__(5, -11.),
                       lambda h: h["samples"][2]["actual_position"].__setitem__(1, 431.),
                       lambda h: h["samples"][3].update(current_tool_id=1),
                       lambda h: h["samples"][1].update(recorded_at=h["samples"][0]["recorded_at"]),
                       lambda h: h["actual_position"].__setitem__(2, 133.)):
            h = home_record()
            change(h)
            with patch.object(Path, "glob", return_value=[Path("初始位置_20261224_214400_123456.json")]), \
                    patch.object(Path, "read_text", return_value=json.dumps(h)), self.assertRaises(ValueError):
                p.load_home("模拟结果")


class WorkflowTests(unittest.TestCase):
    def isolated(self, name, **options):
        patcher = patch.object(p, name, **options)
        result = patcher.start()
        self.addCleanup(patcher.stop)
        return result

    def setUp(self):
        self.trace, self.moves = [], []
        self.stop = Event()
        self.home = home_record()
        self.state = deepcopy(self.home)
        self.target = detection()
        self.session = Item(source=Path("20261225_124500_123456"), check=Mock(),
                            table=Mock(return_value=[(55.,75.), (25.,105.), (85.,105.),
                                                     (25.,45.), (85.,45.)]),
                            result=dict(model="three_finger_center", offset_rank=3,
                                        matrix_mm=[[1.,0.,-13.], [0.,1.,103.], [0.,0.,1.]],
                                        current_tool_id=2, current_user_id=1,
                                        max_mm=2.4, check_mm=2.88,
                                        reference_pose=[40., 180., 60., 180., 0., 0.],
                                        tcp_to_center_tool_mm=[10., 0., 80.]))
        self.profiles = {name: Item(current_tool_id=2, current_user_id=1, z_mm=z) for name, z in
                         (("baseball", 75.), ("tennis", 74.), ("pingpong", 63.))}
        self.arm, self.hand = MagicMock(), MagicMock()
        self.hand.error = None
        self.arm.can_reach.return_value = True
        for obj in (self.arm, self.hand):
            obj.__enter__.return_value = obj
            obj.__exit__.return_value = False
        self.arm_factory = self.isolated("Arm", return_value=self.arm)
        self.gripper_factory = self.isolated("Gripper", return_value=self.hand)
        self.isolated("monotonic", return_value=100.)
        self.read_home = self.isolated("load_home", return_value=deepcopy(self.home))
        self.read_profiles = self.isolated("load_profiles", return_value=deepcopy(self.profiles))
        self.camera = Mock(return_value=scene())
        self.arm.read.side_effect = self.read
        self.arm.origin.side_effect = self.read
        self.arm.preflight.side_effect = lambda *a, **kw: self.trace.append("预检")
        self.arm.move.side_effect = self.move
        for action in ("open", "check_hold", "release"):
            getattr(self.hand, action).side_effect = lambda name=action: self.trace.append(name)
        self.grip_feedback = dict(stable_fingers=(1, 2, 3), angles_deg=[20.,11.,17.], angle_mismatch=False)
        self.hand.grip.side_effect = self.grip
        self.task = p.Task("模拟结果", self.home, self.session, self.profiles,
                           (p.MotionSpeed(7.), p.MotionSpeed(48.,12.), 0.8),
                           self.stop, Mock(), self.camera)

    def read(self):
        self.trace.append("读取")
        return deepcopy(self.state)

    def move(self, pose):
        self.assertFalse(self.stop.is_set())
        self.assertEqual(len(pose), 6)
        self.assertTrue(all(isfinite(x) for x in pose))
        self.moves.append(tuple(pose))
        self.trace.append(f"移动{len(self.moves)}")
        self.state["actual_position"] = list(pose)

    def pick(self):
        return self.task.pick("baseball", self.target)

    def grip(self):
        self.trace.append("grip")
        return deepcopy(self.grip_feedback)

    def missed(self, name="baseball"):
        self.grip_feedback = dict(missed=True, reason="受阻不足三指")
        self.camera.return_value = scene(name)
        return self.task.pick(name, self.target)

    def set_home_pose(self, pose):
        for row in [self.home, *self.home["samples"]]:
            row["actual_position"] = list(pose)
        self.read_home.return_value = deepcopy(self.home)
        self.state = deepcopy(self.home)

    def assert_checked_return(self):
        self.assertIn("预检", self.trace[:self.trace.index("移动1")])
        self.assertEqual(self.arm.preflight.call_args.args[0], tuple(self.moves))
        self.assertEqual(self.moves[-1], tuple(self.home["actual_position"]))

    def assert_centered(self, pose, shift=None):
        # 模拟标定中掌心沿工具 X 偏移 10 mm，参考姿态的偏航为 0°。
        # 不预设规划器选择的偏航，按最终工具点和真实朝向反求掌心。
        if shift is None:
            shift = (expected_right("baseball", self.target.cell), 0.)
        self.assertAlmostEqual(p.vertical(pose[3:]), 0., places=5)
        yaw = radians(pose[5])
        self.assertAlmostEqual(pose[0] + 10*cos(yaw), self.target.arm_xy[0] + 10. + shift[0], places=7)
        self.assertAlmostEqual(pose[1] + 10*sin(yaw), self.target.arm_xy[1] + shift[1], places=7)

    def assert_direct_pick(self, path, name="baseball"):
        self.assertEqual(len(path), 4)
        hover, low, lift, initial = path
        self.assertNotEqual(hover[:2], initial[:2])
        self.assertEqual(hover[:2], low[:2])
        self.assertEqual(hover[3:], low[3:])
        shift = (expected_right(name, self.target.cell), 0.)
        self.assert_centered(hover, shift)
        self.assert_centered(low, shift)
        self.assertEqual(low[2], self.profiles[name].z_mm - EXPECTED_LOWER_MM[name])
        self.assertGreaterEqual(hover[2], self.profiles[name].z_mm + p.GAP)
        self.assertEqual(lift, hover)
        self.assertEqual(initial, tuple(self.home["actual_position"]))

    def passive_feedback(self, pose):
        return dict(self.state, actual_position=list(pose), errcode="0x0", powered_on=1,
                    enabled=True, drag_status=False, emergency_stop=0, protective_stop=0,
                    on_soft_limit=0, curr_tcp_trans_vel=0, paused=False, inpos=True)

    def test_new_home_makes_only_five_passive_reads(self):
        d = self.passive_feedback([-134.660,430.973,164.816,-175.538,3.485,11.621])
        with patch.object(p,"_receive",return_value=d) as stream:
            newer=p.measure_home(self.home,self.profiles,self.stop)
            self.assertEqual(stream.call_count,5)
            self.assertEqual(newer["actual_position"],d["actual_position"])
            self.arm_factory.assert_not_called()
            self.gripper_factory.assert_not_called()
        with patch.object(p,"_receive",return_value=dict(d,drag_status=True)):
            with self.assertRaises(ValueError):
                p.measure_home(self.home,self.profiles,self.stop)

    def test_record_tilted_high_and_low_home(self):
        for z, roll in ((215., 180.), (136., 148.), (55., 180.), (55., -151.)):
            with self.subTest(z=z, roll=roll):
                pose = [-134.660, 430.973, z, roll, 0., 11.621]
                feedback = self.passive_feedback(pose)
                with patch.object(p, "_receive", return_value=feedback) as stream:
                    recorded = p.measure_home(self.home, self.profiles, self.stop)
                self.assertEqual(stream.call_count, 5)
                self.assertEqual(recorded["actual_position"], pose)
                self.assertEqual(recorded["joint_actual_position"], feedback["joint_actual_position"])
                self.assertEqual([s["actual_position"] for s in recorded["samples"]], [pose]*5)
        self.arm_factory.assert_not_called()
        self.gripper_factory.assert_not_called()

    def test_plan_goes_straight_to_upright_hover(self):
        self.set_home_pose((-134.660,430.973,164.816,-175.538,3.485,11.621))
        for name in p.BALLS:
            plan=p.plan_for(self.session,self.home,self.profiles,name,self.target)
            self.assertEqual(plan, p.Plan(plan.hover,plan.pick,plan.home))
            self.assertEqual(plan.via, ())
            self.assert_direct_pick(plan.points(),name)
            self.assertEqual(plan.hover[2], self.profiles[name].z_mm + p.DIAMETER[name])

    def test_grid_right_uses_both_edges_and_robot_rotation(self):
        # 两条横边分别为 (45,35)、(52,26)。转到机械臂坐标后，右移沿 (-61,97)。
        self.session.table.return_value = [(55.,75.), (15.,80.), (60.,115.), (51.,43.), (103.,69.)]
        self.session.result["matrix_mm"] = [[0.,-1.,117.], [1.,0.,123.], [0.,0.,1.]]
        for name, height, cell in (("baseball", 75., 5), ("baseball", 75., 6),
                                   ("tennis", 74., 5), ("pingpong", 63., 5)):
            with self.subTest(ball=name, cell=cell):
                self.target = detection(cell=cell)
                if cell == 6:
                    self.target.table_xy = (102.9, 110.7)
                    self.target.arm_xy = (6.3, 225.9)
                original = deepcopy(self.target)
                scale = expected_right(name, cell) / hypot(61., 97.)
                shift = (-61.*scale, 97.*scale)
                params = (self.session, self.home, self.profiles, name, self.target)
                for plan in (p.plan_for(*params, yaw=-115.), p.plan_route(self.arm, *params)):
                    hover, low, lift, initial = plan.points()
                    self.assert_centered(hover, shift)
                    self.assert_centered(low, shift)
                    self.assertEqual(low[2], height - EXPECTED_LOWER_MM[name])
                    self.assertEqual(hover[2], height + p.DIAMETER[name])
                    self.assertEqual(lift, hover)
                    self.assertEqual(initial, tuple(home_record()["actual_position"]))
                    self.assertEqual(self.target, original)

    def test_invalid_grid_direction_blocks_pick(self):
        for x in (25., float("nan")):
            self.session.table.return_value = [(55.,75.), (25.,105.), (x,105.), (25.,45.), (x,45.)]
            with self.subTest(x=x), self.assertRaisesRegex(ValueError, "向右方向"):
                self.pick()
        self.arm_factory.assert_not_called()
        self.gripper_factory.assert_not_called()

    def test_waypoints_reversed_after_lifting(self):
        plain = p.plan_for(self.session,self.home,self.profiles,"baseball",self.target)
        first = (-80.,365.,155.,180.,0.,18.)
        second = (-25.,290.,168.,180.,0.,28.)
        plan = p.Plan(plain.hover, plain.pick, plain.home, via=(first,second))
        self.assertEqual(plan.points(), (first,second,plain.hover,plain.pick,
                                         plain.hover,second,first,plain.home))

    def test_pick_complete(self):
        self.pick()
        self.arm_factory.assert_called_once_with(self.home, self.stop, speed=p.MotionSpeed(7.), connection=None)
        self.arm.set_speed.assert_called_once_with(p.MotionSpeed(48.,12.))
        self.gripper_factory.assert_called_once_with(self.profiles["baseball"], self.stop, speed=0.8,
                                                     on_pause=ANY, on_resume=ANY)
        self.arm.preflight.assert_called_once_with(tuple(self.moves), home_end=True)
        self.assert_direct_pick(self.moves)
        self.assertEqual(self.trace, [
            "读取", "预检", "读取", "open", "移动1", "移动2", "读取", "grip",
            "check_hold", "移动3", "check_hold", "移动4", "check_hold", "读取", "release"])
        self.assertEqual(self.hand.check_hold.call_count, 3)
        self.arm.__exit__.assert_called_once()
        self.hand.__exit__.assert_called_once()

    def test_missed_grip_keeps_fingers_until_verified_home_for_each_ball(self):
        self.arm.wait_hand.side_effect = lambda: self.trace.append("确认通信")
        self.arm.check_mode.side_effect = lambda: self.trace.append("核实模式")
        for name in self.profiles:
            with self.subTest(ball=name):
                self.trace.clear()
                self.moves.clear()
                self.hand.reset_mock()
                text = self.missed(name)
                self.assertIn("未确认抓稳", text)
                self.assertIn("回到初始位置并松手", text)
                self.assert_direct_pick(self.moves, name)
                self.assert_checked_return()
                # 先核实底点，回程保持手指状态。回位核实之前不能松手或再次收紧。
                grip, lift, home, release = (self.trace.index(step) for step in
                                            ("grip", "移动3", "移动4", "release"))
                before_lift = self.trace[grip+1:lift]
                for check in ("读取", "核实模式", "确认通信", "check_hold"):
                    self.assertIn(check, before_lift)
                self.assertIn("check_hold", self.trace[lift+1:home])
                self.assertIn("check_hold", self.trace[home+1:release])
                self.assertIn("读取", self.trace[home+1:release])
                self.hand.open.assert_called_once_with()
                self.hand.grip.assert_called_once_with()
                self.hand.release.assert_called_once_with()

    def test_missed_grip_preserves_prechecked_return_waypoint(self):
        def via_required(points, *, home_end):
            if len(points) == 4:
                raise p.Unreachable("直达路线不可用")
            self.assertTrue(home_end)
            self.trace.append("预检")
        self.arm.preflight.side_effect = via_required
        checked = []
        self.hand.check_hold.side_effect = lambda: checked.append(len(self.moves))
        self.missed()
        self.arm.set_speed.assert_called_once_with(p.MotionSpeed(48.,12.))
        via, hover, low, lift, back, initial = self.moves
        self.assert_direct_pick((hover, low, lift, initial))
        self.assertEqual(back, via)
        self.assert_checked_return()
        self.assertEqual(checked, [3, 4, 5, 6])
        self.arm_factory.assert_called_once()
        self.hand.release.assert_called_once_with()
        self.assertIn("读取", self.trace[self.trace.index("移动6")+1:self.trace.index("release")])

    def test_tennis_unsettled_last_finger_keeps_pose_and_reports_reason(self):
        self.task.log = Mock()
        self.camera.return_value = scene("tennis")
        reason = "第 2 指未确认受阻"
        self.grip_feedback = dict(missed=True, reason=reason, angles_deg=(25., 10., 24.))
        result = self.task.pick("tennis", self.target)
        self.assertIsInstance(result, p.UnconfirmedReturn)
        self.assertIn(reason, result)
        self.assertIn("回到初始位置并松手", result)
        self.assert_direct_pick(self.moves, "tennis")
        self.assert_checked_return()
        self.assertEqual([step for step in self.trace if step in ("open", "grip", "check_hold", "release")],
                         ["open", "grip", "check_hold", "check_hold", "check_hold", "release"])
        self.assertLess(self.trace.index("移动4"), self.trace.index("release"))
        self.task.log.step.assert_any_call("收紧后复核", reason)
        self.task.log.finish.assert_called_once_with("未确认抓稳", result)

    def test_recovery_fault_preserves_first_reason_and_never_retries(self):
        self.task.log = Mock()
        reason = "收紧后复核未通过"
        self.grip_feedback = dict(missed=True, reason=reason, angles_deg=(20., 11., 17.))
        self.hand.check_hold.side_effect = [None, RuntimeError("反馈中断")]
        with self.assertRaisesRegex(RuntimeError, "反馈中断"):
            self.pick()
        self.assertEqual(len(self.moves), 3)
        self.hand.grip.assert_called_once_with()
        self.hand.release.assert_not_called()
        self.task.log.step.assert_any_call("收紧后复核", reason)
        self.task.log.finish.assert_called_once_with("中止", "反馈中断")

    def test_incomplete_success_reply_cannot_start_normal_return(self):
        # 正常的未抓稳结果由子进程明确标记。若只返回两指却声称成功，不能当作已进入保持状态。
        self.grip_feedback["stable_fingers"] = (1, 3)
        with self.assertRaisesRegex(RuntimeError, "三指收紧复核结果不完整"):
            self.pick()
        self.assertEqual(len(self.moves), 2)
        self.hand.release.assert_not_called()

    def test_empty_miss_reason_blocks_return(self):
        self.grip_feedback = dict(missed=True, reason="  ")
        with self.assertRaisesRegex(RuntimeError, "结果不明确"):
            self.pick()
        self.assertEqual(len(self.moves), 2)
        self.hand.release.assert_not_called()

    def test_inexact_miss_flag_never_triggers_recovery(self):
        self.grip_feedback = dict(missed=1, reason="受阻不足三指")
        with self.assertRaises((ValueError, RuntimeError)):
            self.pick()
        self.assertEqual(len(self.moves), 2)
        self.hand.release.assert_not_called()

    def test_grip_exception_with_miss_text_is_not_a_recovery_signal(self):
        self.hand.grip.side_effect = RuntimeError("受阻不足三指，反馈中断")
        with self.assertRaisesRegex(RuntimeError, "反馈中断"):
            self.pick()
        self.assertEqual(len(self.moves), 2)
        self.hand.release.assert_not_called()

    def test_cancelled_miss_does_not_return_or_release(self):
        def cancel():
            self.stop.set()
            return self.grip()
        self.hand.grip.side_effect = cancel
        with self.assertRaises(InterruptedError):
            self.missed()
        self.assertEqual(len(self.moves), 2)
        self.hand.release.assert_not_called()

    def test_wrong_pick_position_on_miss_blocks_return_and_release(self):
        def drift():
            self.state["actual_position"][2] += 4.
            return self.grip()
        self.hand.grip.side_effect = drift
        with self.assertRaises((RuntimeError, ValueError)):
            self.missed()
        self.assertEqual(len(self.moves), 2)
        self.hand.release.assert_not_called()

    def test_mode_change_on_miss_blocks_lift(self):
        def check_mode():
            if self.hand.grip.called:
                raise RuntimeError("控制模式已改变")
        self.arm.check_mode.side_effect = check_mode
        with self.assertRaisesRegex(RuntimeError, "控制模式已改变"):
            self.missed()
        self.assertEqual(len(self.moves), 2)
        self.hand.release.assert_not_called()

    def test_stop_after_miss_lift_prevents_horizontal_motion_or_release(self):
        def stop_after_lift(pose):
            self.move(pose)
            if len(self.moves) == 3:
                self.stop.set()
        self.arm.move.side_effect = stop_after_lift
        with self.assertRaises(InterruptedError):
            self.missed()
        self.assertEqual(len(self.moves), 3)
        self.assertEqual(self.moves[0], self.moves[-1])
        self.hand.release.assert_not_called()

    def test_hand_timeout_after_miss_blocks_lift(self):
        def wait():
            if self.hand.grip.called:
                raise TimeoutError("通信未恢复")
        self.arm.wait_hand.side_effect = wait
        with self.assertRaisesRegex(TimeoutError, "通信未恢复"):
            self.missed()
        self.assertEqual(len(self.moves), 2)
        self.hand.release.assert_not_called()

    def test_miss_camera_disconnect_after_lift_blocks_horizontal_motion(self):
        self.camera.side_effect = lambda: None if len(self.moves) >= 3 else scene()
        with self.assertRaises((RuntimeError, ValueError)):
            self.missed()
        self.assertEqual(len(self.moves), 3)
        self.assertEqual(self.moves[0], self.moves[-1])
        self.hand.release.assert_not_called()

    def test_lost_hold_feedback_stops_miss_return_at_current_point(self):
        for completed in (0, 1, 2):
            with self.subTest(return_segments=completed):
                self.set_home_pose(self.home["actual_position"])
                self.moves.clear()
                self.hand.check_hold.side_effect = [None]*completed + [RuntimeError("保持反馈失效")]
                with self.assertRaisesRegex(RuntimeError, "保持反馈失效"):
                    self.missed()
                self.assertEqual(len(self.moves), 2+completed)
                self.hand.release.assert_not_called()

    def test_miss_arm_failure_does_not_retry_or_release(self):
        def fail_lift(pose):
            self.move(pose)
            if len(self.moves) == 3:
                raise TimeoutError("撤回超时")
        self.arm.move.side_effect = fail_lift
        with self.assertRaisesRegex(TimeoutError, "撤回超时"):
            self.missed()
        self.assertEqual(len(self.moves), 3)
        self.hand.release.assert_not_called()

    def test_miss_final_home_requires_actual_joint_match(self):
        def wrong_joint(pose):
            self.move(pose)
            if len(self.moves) == 4:
                self.state["joint_actual_position"][5] -= 360.
        self.arm.move.side_effect = wrong_joint
        with self.assertRaises((ValueError, RuntimeError)):
            self.missed()
        self.assert_direct_pick(self.moves)
        self.hand.release.assert_not_called()

    def test_miss_release_failure_at_home_is_not_retried(self):
        self.hand.release.side_effect = RuntimeError("松手未完成")
        with self.assertRaisesRegex(RuntimeError, "松手未完成"):
            self.missed()
        self.assert_direct_pick(self.moves)
        self.hand.release.assert_called_once_with()

    def test_current_limited_grip_can_complete_return(self):
        self.grip_feedback.update(current_stop=(0, -214, 0), angle_mismatch=True)
        result = self.pick()
        self.assertIn("停止加力", result)
        self.assert_checked_return()
        self.hand.release.assert_called_once_with()

    def test_stable_grip_angle_mismatch_reports_and_completes_return(self):
        self.grip_feedback = dict(stable_fingers=(1, 2, 3), angles_deg=[22.,13.,18.], angle_mismatch=True)
        result = self.pick()
        self.assert_direct_pick(self.moves)
        self.assert_checked_return()
        self.hand.grip.assert_called_once_with()
        self.assertEqual(self.hand.check_hold.call_count, 3)
        self.hand.release.assert_called_once_with()
        self.assertEqual(self.trace[-1], "release")
        self.assertIn("实测", result)
        self.assertIn("22", result)

    def test_no_finger_command_until_descent_completes(self):
        # 三指张开后，直到机械臂下降到位前，不再下发手指动作或检查夹持。
        events = []
        def camera():
            if len(self.moves) == 1:
                events.append("悬停复核")
            return scene()
        def move(pose):
            if len(self.moves) == 1:
                self.hand.open.assert_called_once_with()
                self.hand.grip.assert_not_called()
                self.hand.check_hold.assert_not_called()
                self.assertEqual(events, ["悬停复核"])
                self.assertEqual(pose[2], self.profiles["baseball"].z_mm - 5.)
                self.move(pose)
                events.append("下降到位")
            else:
                self.move(pose)
        def grip():
            self.assertEqual(len(self.moves), 2)
            self.assertEqual(self.state["actual_position"][2], self.profiles["baseball"].z_mm - 5.)
            self.assertEqual(events[-1], "下降到位")
            events.append("收紧")
            return self.grip()
        self.camera.side_effect = camera
        self.arm.move.side_effect = move
        self.hand.grip.side_effect = grip
        self.pick()
        self.assertEqual(events, ["悬停复核", "下降到位", "收紧"])
        self.hand.release.assert_called_once()

    def test_hard_fault_while_descending_prevents_grip(self):
        def move(pose):
            if len(self.moves) == 1:
                self.hand.open.assert_called_once_with()
                self.assertEqual(pose[2], self.profiles["baseball"].z_mm - 5.)
                self.hand.error = "三指电流保护"
                self.stop.set()
                raise InterruptedError("下降中止")
            self.move(pose)
        self.arm.move.side_effect = move
        with self.assertRaisesRegex(RuntimeError, "三指电流保护"):
            self.pick()
        self.assertEqual(self.arm.move.call_count, 2)
        self.hand.grip.assert_not_called()
        self.hand.release.assert_not_called()
        self.assertEqual(len(self.moves), 1)

    def test_each_ball_uses_its_own_height_and_hand(self):
        original = deepcopy(self.profiles)
        for name, profile in self.profiles.items():
            with self.subTest(ball=name):
                self.moves.clear()
                self.camera.return_value = scene(name)
                self.task.pick(name, self.target)
                self.assert_direct_pick(self.moves, name)
                self.assertEqual(self.moves[0][2], original[name].z_mm + p.DIAMETER[name])
                self.assertEqual(self.profiles, original)
                self.assertEqual(self.target, detection())
                self.gripper_factory.assert_called_with(profile, self.stop, speed=0.8,
                                                        on_pause=ANY, on_resume=ANY)

    def test_home_only_lifts_before_travel_and_never_opens_hand(self):
        self.state["actual_position"] = [42., 178., 72., 180., 0., 90.]
        self.camera.return_value = scene(None)
        self.task.home_only()
        self.arm_factory.assert_called_once_with(self.home, self.stop, speed=p.MotionSpeed(48.,12.),
                                                 connection=None, returning=True)
        self.assertEqual(len(self.moves), 2)
        self.assertEqual(self.moves[0][:2], (42.,178.))
        self.assertGreaterEqual(self.moves[0][2],max(v.z_mm for v in self.profiles.values())+p.GAP)
        self.assert_checked_return()
        self.arm.preflight.assert_called_once_with(tuple(self.moves), home_end=True, returning=True)
        self.assertEqual(self.trace[-1], "读取")
        self.gripper_factory.assert_not_called()
        self.camera.assert_called()

    def test_home_only_accepts_short_return_and_reuses_connection(self):
        self.task.connection = MagicMock()
        self.state["actual_position"][0] += 50.
        self.camera.return_value = scene(None)
        self.task.home_only()
        self.arm_factory.assert_called_once_with(self.home, self.stop, speed=p.MotionSpeed(48.,12.),
                                                 connection=self.task.connection, returning=True)
        self.assertEqual(self.moves, [tuple(self.home["actual_position"])])
        self.gripper_factory.assert_not_called()

    def test_obstacle_blocks_return(self):
        self.state["actual_position"] = [42., 178., 72., 180., 0., 90.]
        with self.assertRaisesRegex(ValueError, "转腕路径"):
            self.task.home_only()
        self.arm.move.assert_not_called()
        self.gripper_factory.assert_not_called()

    def test_direct_return_from_above_combines_motion_and_rotation(self):
        start = (42., 178., 180., 150., 13., 90.)
        self.state["actual_position"] = list(start)
        self.camera.return_value = scene(None)
        self.task.home_only()
        self.assertEqual(self.moves, [tuple(self.home["actual_position"])])
        self.assert_checked_return()
        self.arm.preflight.assert_called_once_with(tuple(self.moves), home_end=True, returning=True)
        self.gripper_factory.assert_not_called()

    def test_return_from_below_straightens_while_lifting(self):
        start = (42., 178., 70., 150., 13., 90.)
        self.state["actual_position"] = list(start)
        self.camera.return_value = scene(None)
        self.task.home_only()
        self.assertEqual(len(self.moves), 2)
        self.assertEqual(self.moves[0][:2], start[:2])
        self.assertGreaterEqual(self.moves[0][2], max(v.z_mm for v in self.profiles.values())+p.GAP)
        self.assertAlmostEqual(p.vertical(self.moves[0][3:]), 0., places=5)
        self.assert_checked_return()
        self.gripper_factory.assert_not_called()

    def test_return_to_tilted_home_below_all_grip_heights(self):
        self.set_home_pose((-130., 430., 55., -151., 9., -13.5))
        start = (42., 178., 115., 153., -10., 90.)
        self.state["actual_position"] = list(start)
        self.camera.return_value = scene(None)
        self.task.home_only()
        self.assertEqual(self.moves, [tuple(self.home["actual_position"])])
        self.assert_checked_return()
        self.assertEqual(self.trace[-1], "读取")
        self.gripper_factory.assert_not_called()

    def test_low_home_is_not_a_ceiling(self):
        self.set_home_pose((-130., 430., 55., 180., 0., 0.))
        self.pick()
        self.assert_direct_pick(self.moves)
        self.assertGreater(self.moves[0][2], self.home["actual_position"][2])
        self.assert_checked_return()
        self.hand.release.assert_called_once()

    def test_pick_from_tilted_home_restores_exact_pose_before_release(self):
        start = (-130.125, 430.25, 136.3, -151.25, 11.5, -23.375)
        self.set_home_pose(start)
        self.pick()
        self.assert_direct_pick(self.moves)
        self.assert_checked_return()
        self.assertEqual(self.trace[-1], "release")
        self.assertIn("读取", self.trace[self.trace.index(f"移动{len(self.moves)}")+1:-1])

    def test_pick_at_and_above_home_height(self):
        for z in (141., 142.):
            self.moves.clear()
            self.profiles["baseball"].z_mm = self.read_profiles.return_value["baseball"].z_mm = z
            self.pick()
            self.assert_direct_pick(self.moves)

    def test_bad_height_still_invalid(self):
        for z in (5., 4., 0., -1., float("inf"), float("nan")):
            self.profiles["baseball"].z_mm = self.read_profiles.return_value["baseball"].z_mm = z
            with self.assertRaisesRegex(ValueError,"高度"):
                self.pick()
        self.arm_factory.assert_not_called()

    def test_camera_disconnected_after_grip_blocks_lift(self):
        self.camera.side_effect = [scene(), scene(), scene(), None]
        with self.assertRaises(ValueError):
            self.pick()
        self.assertEqual(len(self.moves), 2)
        self.hand.grip.assert_called_once()
        self.hand.release.assert_not_called()

    def test_already_home_does_not_send_motion(self):
        self.task.home_only()
        self.arm.move.assert_not_called()
        self.arm.preflight.assert_not_called()
        self.gripper_factory.assert_not_called()

    def test_home_only_checks_final_pose(self):
        self.state["actual_position"][0] += 120
        self.camera.return_value = scene(None)
        self.arm.move.side_effect = None
        with self.assertRaisesRegex(RuntimeError, "未能核实"):
            self.task.home_only()
        self.gripper_factory.assert_not_called()

    def test_home_only_rejects_wrong_frame(self):
        self.state["current_tool_id"] = 0
        with self.assertRaises(ValueError):
            self.task.home_only()
        self.arm.move.assert_not_called()
        self.gripper_factory.assert_not_called()

    def test_initial_joint_mismatch_forbids_pick(self):
        # 工具点相同也不能把第六轴绕了一圈当作已经回位。
        self.state["joint_actual_position"][5] -= 360.
        with self.assertRaisesRegex(ValueError, "回到初始位置"):
            self.pick()
        self.arm.preflight.assert_not_called()
        self.arm.move.assert_not_called()
        self.gripper_factory.assert_not_called()

    def test_preflight_fault_does_not_connect_hand(self):
        self.arm.preflight.side_effect = ValueError("模拟不可达")
        with self.assertRaisesRegex(ValueError, "模拟不可达"):
            self.pick()
        self.arm.move.assert_not_called()
        self.gripper_factory.assert_not_called()
        self.arm.__exit__.assert_called_once()

    def test_failed_mode_check_prevents_opening_hand(self):
        self.arm.check_mode.side_effect = RuntimeError("模拟模式检查失败")
        with self.assertRaisesRegex(RuntimeError, "模拟模式检查失败"):
            self.pick()
        self.hand.open.assert_not_called()
        self.hand.grip.assert_not_called()
        self.arm.move.assert_not_called()

    def test_invalid_scene_or_moved_ball_before_departure(self):
        for bad in [None, scene(at=98.), scene(at=101.), scene(None), scene(stable=False),
                    scene(inside=False), scene(xy=(58.1, 75.)), scene(issues=("检测异常",))]:
            self.camera.return_value = bad
            with self.assertRaises(ValueError):
                self.pick()
        self.arm_factory.assert_not_called()
        self.gripper_factory.assert_not_called()

    def test_nearby_ball_blocks_pick(self):
        self.camera.return_value.balls["tennis"] = detection((100., 85.))
        with self.assertRaisesRegex(ValueError, "过近"):
            self.pick()
        self.arm_factory.assert_not_called()

    def test_full_grid_only_uses_vision_boundary(self):
        for cell, xy in [(1, (-17., 143.)), (3, (113., 142.)), (9, (113., 12.))]:
            view = scene(cell=cell, xy=xy)
            self.assertEqual(p.visible(view, "baseball").cell, cell)
        self.camera.return_value = scene(cell=4)
        with self.assertRaisesRegex(ValueError, "球位"):
            self.pick()
        self.arm_factory.assert_not_called()

    def test_reduced_height_route_over_entire_grid(self):
        self.camera.return_value = scene(cell=9, xy=(113., 12.))
        self.target = self.camera.return_value.balls["baseball"]
        self.arm.can_reach.side_effect = lambda pose: pose[0] < 0 or pose[2] <= 111.
        text = self.pick()
        self.assertIn("第 9 格", text)
        self.assert_direct_pick(self.moves)
        self.assertLessEqual(self.moves[0][2],111.)
        self.assertIn(f"{self.moves[0][2]:.1f} mm", text)
        self.arm.preflight.assert_called_once_with(tuple(self.moves), home_end=True)
        self.assertEqual(self.trace[-1], "release")

    def test_unreachable_rechecks_another_candidate_before_moving(self):
        self.arm.preflight.side_effect = [p.Unreachable("不可达"), None]
        self.pick()
        self.assertEqual(self.arm.preflight.call_count, 2)
        first, second = (call.args[0] for call in self.arm.preflight.call_args_list)
        self.assertNotEqual(first, second)
        self.assertEqual(tuple(self.moves), second)
        self.assert_centered(self.moves[len(self.moves)//2-1])

    def test_intermediate_waypoint_when_direct_preflight_fails(self):
        def try_route(points, *, home_end):
            self.assertTrue(home_end)
            if len(points) == 4:
                raise p.Unreachable("直线段受限")
        self.arm.preflight.side_effect = try_route
        self.pick()
        self.assertEqual(len(self.arm.preflight.call_args_list[0].args[0]),4)
        self.assertEqual(tuple(self.moves),self.arm.preflight.call_args.args[0])
        via, hover, low, lift, back, home = self.moves
        self.assertEqual(via,back)
        self.assertNotEqual(via[:2],home[:2])
        self.assertNotEqual(via[:2],hover[:2])
        self.assert_direct_pick((hover,low,lift,home))
        self.hand.release.assert_called_once()

    def test_synchronized_wrist_at_fast_travel_speed(self):
        self.set_home_pose((-130.,430.,136.,147.,11.,-35.))
        self.task.outbound_speed = p.MotionSpeed(200.,30.)
        self.task.return_speed = p.MotionSpeed(65.,8.)
        switches = []
        self.arm.set_speed.side_effect = lambda speed: switches.append((len(self.moves),speed))
        with patch.object(p, "plan_route", wraps=p.plan_route) as route:
            self.pick()
        self.assertEqual(route.call_args.kwargs["speed"],p.MotionSpeed(200.,30.))
        self.assertEqual(route.call_args.kwargs["return_speed"],p.MotionSpeed(65.,8.))
        self.assertEqual(switches,[(2,p.MotionSpeed(65.,8.))])
        self.assert_direct_pick(self.moves)
        self.assertNotEqual(self.moves[0][3:],self.moves[-1][3:])
        self.assertEqual(self.arm_factory.call_args.kwargs["speed"],p.MotionSpeed(200.,30.))

    def test_replan_yaw_recomputes_palm_center(self):
        # 首个候选朝向在模拟关节限位外，判断换朝向后掌心仍在同一目标正上方。
        rejected = []
        def reachable(pose):
            if pose[0] < 0:
                return True
            if not rejected:
                rejected.append(pose[5])
            return pose[5] != rejected[0]
        self.arm.can_reach.side_effect = reachable
        self.pick()
        self.assert_direct_pick(self.moves)
        self.assertNotEqual(self.moves[0][5],rejected[0])

    def test_neighbor_does_not_block_a_lower_reachable_hover(self):
        for row in [self.home, self.state, self.read_home.return_value]:
            row["actual_position"][2] = 165.
        other = detection((125.,75.),cell=6)
        other.arm_xy = (112.,178.)
        self.camera.return_value.balls["tennis"] = other
        self.arm.can_reach.side_effect = lambda pose: pose[0] < 0 or pose[2] < 125.
        self.pick()
        self.assert_direct_pick(self.moves)
        self.assertLess(self.moves[0][2], 125.)
        self.assert_checked_return()
        self.hand.release.assert_called_once()

    def test_sweep_checks_middle_of_offset_arc(self):
        self.session.result["tcp_to_center_tool_mm"]=[80.,0.,0.]
        # 掌心从下方转到上方。邻球只与圆弧中段相交，不在两端的保护圆内。
        other = detection((200.,0.))
        other.arm_xy=(140.,0.)
        with self.assertRaisesRegex(p.Blocked, "横移"):
            p._clearance(self.session, (0.,320.,110.,180.,0.,85.),
                         (0.,-320.,110.,180.,0.,-85.), {"tennis":other},
                         self.profiles, "baseball")

    def test_check_sloped_sweep_at_first_possible_overlap(self):
        self.session.result["tcp_to_center_tool_mm"]=[0.,0.,0.]
        other = detection()
        other.arm_xy=(250.,0.)
        start=(0.,0.,100.,180.,0.,0.)
        with self.assertRaisesRegex(p.Blocked, "横移"):
            p._clearance(self.session,(500.,0.,210.,180.,0.,0.),start,
                         {"tennis":other},self.profiles,"baseball")
        self.assertFalse(p._clearance(self.session,(500.,0.,400.,180.,0.,0.),start,
                                     {"tennis":other},self.profiles,"baseball"))

    def test_unreachable_no_gripper_and_no_motion(self):
        self.arm.can_reach.return_value = False
        with self.assertRaises(p.Unreachable):
            self.pick()
        self.arm.move.assert_not_called()
        self.gripper_factory.assert_not_called()

    def test_low_return_path_is_checked_from_actual_height(self):
        self.camera.return_value = scene(None)
        self.state["actual_position"] = [42., 178., 70., 180., 0., 90.]
        self.arm.preflight.side_effect = [p.Unreachable("高处不可达"), None]
        self.task.home_only()
        first, second = (call.args[0] for call in self.arm.preflight.call_args_list)
        self.assertNotEqual(first, second)
        self.assertEqual(second, tuple(self.moves))
        self.assertEqual(self.moves[0][:2], (42.,178.))
        self.assertGreaterEqual(self.moves[0][2],max(v.z_mm for v in self.profiles.values())+p.GAP)
        self.assertEqual(self.moves[-1], tuple(self.home["actual_position"]))
        self.gripper_factory.assert_not_called()

    def test_slow_failed_preflight_does_not_expire_next_return_route(self):
        self.state["actual_position"] = [42.,178.,70.,180.,0.,90.]
        clock = [100.]
        p.monotonic.side_effect = lambda: clock[0]
        self.camera.side_effect = lambda: scene(None,at=clock[0])
        def check(*args,**kwargs):
            self.trace.append("预检")
            clock[0] += 2.
            if self.arm.preflight.call_count == 1:
                raise p.Unreachable("途中受限")
        self.arm.preflight.side_effect = check
        self.task.home_only()
        self.assertEqual(self.arm.preflight.call_count,2)
        self.assert_checked_return()
        self.gripper_factory.assert_not_called()

    def test_alternate_departure_when_straightening_hits_j5_limit(self):
        self.camera.return_value = scene(None)
        self.state["actual_position"] = [42.,178.,70.,-179.,15.,17.]
        self.arm.can_reach.side_effect = lambda pose: pose[0] < 0 or pose[5] >= 87.
        self.task.home_only()
        self.assertEqual(self.moves[0][:2],(42.,178.))
        self.assertGreaterEqual(self.moves[0][5],87.)
        self.assertAlmostEqual(p.vertical(self.moves[0][3:]),0.,places=5)
        self.assertEqual(self.moves[-1], tuple(self.home["actual_position"]))
        self.gripper_factory.assert_not_called()

    def test_temporarily_missing_during_opening_waits_then_checks_position(self):
        self.camera.side_effect = [scene(), scene(None), scene(stable=False), scene(xy=(57.8,75.)),
                                   scene(), scene(), scene(), scene()]
        self.pick()
        self.assert_direct_pick(self.moves)
        self.hand.open.assert_called_once()
        self.hand.release.assert_called_once()

    def test_one_late_frame_requires_a_new_current_picture(self):
        self.camera.side_effect = [scene(), scene(at=99.), scene(xy=(60.,75.))]
        with self.assertRaisesRegex(ValueError, "球位"):
            self.pick()
        self.arm.move.assert_not_called()
        self.hand.release.assert_not_called()

    def test_stop_while_waiting_for_frame(self):
        self.camera.return_value = scene(stable=False)
        self.task.report.side_effect = lambda _: self.stop.set()
        with self.assertRaises(InterruptedError):
            self.pick()
        self.arm_factory.assert_not_called()

    def test_small_encoder_drift_at_home_does_not_request_another_move(self):
        self.state["actual_position"][0] += .8
        self.state["actual_position"][4] += .4
        self.state["joint_actual_position"][0] -= .9
        self.task.home_only()
        self.arm.move.assert_not_called()
        self.gripper_factory.assert_not_called()

    def test_three_nonoverlapping_balls_allow_reachable_hover(self):
        for h in [self.state, self.home, self.read_home.return_value]:
            h["actual_position"][2] = 164.
        neighbor = detection((125., 75.), cell=6)
        neighbor.arm_xy = (112., 178.)
        third = detection((55., 10.), cell=8)
        third.arm_xy = (42., 113.)
        self.camera.return_value.balls.update(tennis=neighbor, pingpong=third)
        # 限制模拟机械臂在球上方的可达高度，验证不会把旁球外廓推算值强加给悬停点。
        self.arm.can_reach.side_effect = lambda pose: pose[0] < 0 or pose[2] <= 135.
        before = self.camera.return_value
        self.camera.side_effect = lambda: before if not self.moves else scene(None)
        def lock_positions(balls):
            self.assertEqual(self.camera.call_count, 2)
            self.assertFalse(self.moves)
            self.assertEqual(balls, before.balls)
        self.task.lock_view = Mock(side_effect=lock_positions)
        self.pick()
        self.task.lock_view.assert_called_once()
        self.assert_direct_pick(self.moves)
        self.assertLessEqual(self.moves[0][2],135.)
        self.assert_checked_return()
        self.assertLess(self.trace.index("grip"), self.trace.index("check_hold"))
        self.assertEqual(self.trace[-1], "release")

    def test_obstacle_at_departure_blocks_all_approaches(self):
        neighbor = detection((-5., 107.), cell=1)
        neighbor.arm_xy = tuple(self.home["actual_position"][:2])
        self.camera.return_value.balls["tennis"] = neighbor
        with self.assertRaisesRegex(p.Blocked, "网球"):
            self.pick()
        self.arm.move.assert_not_called()
        self.gripper_factory.assert_not_called()

    def test_communication_callbacks_only_signal_then_verify(self):
        def on_open():
            args = self.gripper_factory.call_args.kwargs
            args["on_pause"]("暂无响应")
            args["on_resume"]()
            self.arm.pause_hand.assert_called_once_with("暂无响应")
            self.arm.resume_hand.assert_called_once()
            self.arm.move.assert_not_called()
            self.arm.verify_resume()
        self.hand.open.side_effect = on_open
        self.pick()
        reports = [call.args[0] for call in self.task.report.call_args_list]
        self.assertTrue(any(msg.startswith("通信暂停") for msg in reports))
        self.assertTrue(any(msg.startswith("通信恢复") for msg in reports))
        self.arm.wait_hand.assert_called()

    def test_bad_camera_after_recovery_prevents_departure(self):
        def on_open():
            args = self.gripper_factory.call_args.kwargs
            args["on_pause"]("暂无响应")
            args["on_resume"]()
            self.camera.return_value = scene(xy=(60., 75.))
            self.arm.verify_resume()
        self.hand.open.side_effect = on_open
        with self.assertRaisesRegex(ValueError, "球位"):
            self.pick()
        self.arm.move.assert_not_called()

    def test_finger_error_reported_instead_of_cancel(self):
        def hold():
            self.hand.error = "三指电流保护"
            self.stop.set()
            raise InterruptedError("取消")
        self.hand.check_hold.side_effect = hold
        with self.assertRaisesRegex(RuntimeError, "三指电流保护"):
            self.pick()
        self.hand.release.assert_not_called()

    def test_target_cell_changed_before_departure(self):
        self.camera.side_effect = [scene(), scene(cell=6)]
        with self.assertRaisesRegex(ValueError, "球位"):
            self.pick()
        self.arm.move.assert_not_called()
        self.hand.grip.assert_not_called()

    def test_ball_moved_while_opening(self):
        self.camera.side_effect = [scene(), scene(xy=(59., 75.))]
        with self.assertRaisesRegex(ValueError, "球位"):
            self.pick()
        self.hand.open.assert_called_once()
        self.arm.move.assert_not_called()
        self.hand.grip.assert_not_called()

    def test_invalid_calibration(self):
        for key, invalid in (("offset_rank", 2), ("check_mm", 5.001), ("max_mm", 5.001),
                             ("model", "wrong"), ("current_user_id", 0)):
            with patch.dict(self.session.result, {key: invalid}), self.assertRaises(ValueError):
                self.pick()
        self.arm_factory.assert_not_called()

    def test_drop_distance_checked_after_ball_specific_shift(self):
        # 右移后与放球点恰好相距 100 mm 时拒绝，超过时允许。
        for name, cell, x in (("baseball", 5, -240.), ("baseball", 6, -250.),
                              ("tennis", 6, -235.), ("pingpong", 6, -235.)):
            with self.subTest(ball=name, cell=cell):
                self.camera.return_value = scene(name, cell=cell)
                target = self.camera.return_value.balls[name]
                target.arm_xy = (x, 430.)
                with self.assertRaisesRegex(ValueError, "10 厘米"):
                    self.task.pick(name, target)
                target.arm_xy = (x - 0.1, 430.)
                plan = p.plan_for(self.session, self.home, self.profiles, name, target, yaw=0.)
                self.assertAlmostEqual(plan.pick[0], -230.1)
                self.assertEqual(plan.home, tuple(self.home["actual_position"]))
        self.arm_factory.assert_not_called()

    def test_five_mm_registration_limit_is_inclusive(self):
        for fit, check in ((3.001, 4.), (5., 5.)):
            with self.subTest(fit=fit, check=check), patch.dict(
                    self.session.result, max_mm=fit, check_mm=check):
                plan = p.plan_for(self.session, self.home, self.profiles, "baseball", self.target)
                self.assert_centered(plan.pick)

    def test_registration_excess_requires_explicit_confirmation(self):
        for key in ("max_mm", "check_mm"):
            for flag in (False, None, 1, "true"):
                with self.subTest(key=key, flag=flag), patch.dict(
                        self.session.result, {key: 5.001, "error_confirmed": flag}):
                    with self.assertRaisesRegex(ValueError, "尚未确认"):
                        self.pick()
        self.arm_factory.assert_not_called()
        self.gripper_factory.assert_not_called()

    def test_confirmed_excess_allows_pick_but_cannot_override_invalid_data(self):
        for key in ("max_mm", "check_mm"):
            for bad in (-1., float("inf"), float("nan")):
                with self.subTest(key=key, bad=bad), patch.dict(
                        self.session.result, {key: bad, "error_confirmed": True}):
                    with self.assertRaises(ValueError):
                        self.pick()
        self.arm_factory.assert_not_called()
        self.session.result.update(max_mm=5.001, check_mm=6.1, error_confirmed=True)
        self.pick()
        self.assert_checked_return()

    def test_changed_calibration_blocks_start(self):
        self.session.check.side_effect = ValueError("标定文件已更新")
        for action in (self.pick, self.task.home_only):
            with self.assertRaisesRegex(ValueError, "标定文件已更新"):
                action()
        self.arm_factory.assert_not_called()
        self.gripper_factory.assert_not_called()

    def test_changed_calibration_after_planning_blocks_open(self):
        self.session.check.side_effect = [None, ValueError("标定文件已更新")]
        with self.assertRaisesRegex(ValueError, "标定文件已更新"):
            self.pick()
        self.read_profiles.assert_called_once_with("模拟结果")
        self.arm.move.assert_not_called()
        self.gripper_factory.assert_not_called()

    def test_changed_home_or_profile_blocks_start(self):
        self.read_home.return_value["actual_position"][2] = 130.
        with self.assertRaisesRegex(ValueError, "初始位置"):
            self.pick()
        self.read_home.return_value = deepcopy(self.home)
        self.read_profiles.return_value["tennis"].z_mm = 76.
        with self.assertRaisesRegex(ValueError, "球的记录"):
            self.pick()
        self.arm_factory.assert_not_called()

    def test_cancel_before_connection(self):
        self.stop.set()
        for action in (self.pick, self.task.home_only):
            with self.assertRaises(InterruptedError):
                action()
        self.arm_factory.assert_not_called()
        self.gripper_factory.assert_not_called()

    def assert_stopped_at_hover(self):
        self.assertEqual(len(self.moves), 1)
        self.assert_centered(self.moves[0])
        self.assertGreater(self.moves[-1][2], self.profiles["baseball"].z_mm)
        self.hand.grip.assert_not_called()
        self.hand.release.assert_not_called()

    def test_cancel_at_hover(self):
        def stop_at_hover(pose):
            self.move(pose)
            if len(self.moves) == 1:
                self.stop.set()
        self.arm.move.side_effect = stop_at_hover
        with self.assertRaises(InterruptedError):
            self.pick()
        self.assert_stopped_at_hover()

    def test_cancel_while_waiting_for_camera_to_update(self):
        def cancel_when_waiting(message):
            if len(self.moves) == 1 and "等待" in message:
                self.stop.set()
        self.task.report.side_effect = cancel_when_waiting
        self.camera.side_effect = [scene(), scene(), scene(at=99.)]
        with self.assertRaises(InterruptedError):
            self.pick()
        self.assert_stopped_at_hover()

    def test_cancel_during_final_camera_read_prevents_descent(self):
        def read_and_cancel():
            if len(self.moves) == 1:
                self.stop.set()
            return scene()
        self.camera.side_effect = read_and_cancel
        with self.assertRaises(InterruptedError):
            self.pick()
        self.assert_stopped_at_hover()

    def test_last_position_check_before_horizontal_travel_rejects_issues(self):
        self.camera.side_effect = [scene(), scene(issues=("工作区异常",))]
        with self.assertRaisesRegex(ValueError, "工作区异常"):
            self.pick()
        self.arm.move.assert_not_called()
        self.hand.grip.assert_not_called()

    def test_new_obstacle_before_horizontal_travel(self):
        blocked = scene()
        obstacle = detection((255., 75.), cell=4)
        obstacle.arm_xy = (-45., 305.)
        blocked.balls["tennis"] = obstacle
        self.camera.side_effect = [scene(), blocked]
        with self.assertRaisesRegex(ValueError, "网球"):
            self.pick()
        self.arm.move.assert_not_called()
        self.hand.grip.assert_not_called()

    def test_only_timestamps_are_read_after_departure(self):
        stages = []
        def observe():
            stages.append(len(self.moves))
            # 平移后仅提供时间戳，读取球位、检测结果或多框信息会直接失败。
            if not self.moves:
                self.assertEqual(self.hand.open.call_count, len(stages)-1)
                return scene()
            return Item(at=100.)
        self.camera.side_effect = observe
        self.pick()
        self.assertEqual(stages[:2], [0, 0])
        self.assertTrue(all(stage > 0 for stage in stages[2:]))
        self.assertIn(1, stages)
        self.assertIn(2, stages)
        self.hand.release.assert_called_once()

    def test_shifted_detections_after_departure_do_not_retarget(self):
        shifted = scene(xy=(90., 20.), cell=9)
        shifted.balls["baseball"].arm_xy = (120., 10.)
        self.camera.side_effect = lambda: scene() if not self.moves else shifted
        self.pick()
        self.assertEqual(tuple(self.moves), self.arm.preflight.call_args.args[0])
        self.assert_direct_pick(self.moves)
        self.hand.release.assert_called_once()

    def test_after_departure_occlusion_and_conflicting_detections_do_not_interrupt(self):
        # 相机仍在工作，手掌入画后可能遮住目标或造成重复框。
        for view in (scene(None, at=99.95), scene(stable=False),
                     scene(issues=("同格多框",)), scene(None, issues=("重复检测",))):
            with self.subTest(view=view):
                self.moves.clear()
                self.camera.side_effect = lambda: scene() if not self.moves else view
                self.pick()
                self.assert_direct_pick(self.moves)
                self.assertEqual(self.trace[-1], "release")

    def test_resume_after_departure_requires_new_frame_without_new_ball_positions(self):
        def move_then_recover(pose):
            self.move(pose)
            if len(self.moves) == 1:
                callbacks = self.gripper_factory.call_args.kwargs
                callbacks["on_pause"]("暂无响应")
                callbacks["on_resume"]()
                before = self.camera.call_count
                self.arm.verify_resume()
                self.assertEqual(self.camera.call_count, before+2)
        self.arm.move.side_effect = move_then_recover
        self.camera.side_effect = [scene(), scene(), scene(None, at=99.95),
                                   scene(None, at=100., issues=("重复检测",)),
                                   scene(None), scene(None), scene(None)]
        self.pick()
        self.arm.pause_hand.assert_called_once()
        self.arm.resume_hand.assert_called_once()
        self.hand.release.assert_called_once()

    def test_stale_camera_at_hover_stops_before_descent(self):
        self.camera.side_effect = [scene(), scene(), scene(None, at=97.)]
        with self.assertRaises(ValueError):
            self.pick()
        self.assert_stopped_at_hover()

    def test_camera_interruption_at_hover_immediately_stops(self):
        self.camera.side_effect = [scene(), scene(), None]
        with self.assertRaises(ValueError):
            self.pick()
        self.assertEqual(self.camera.call_count, 3)
        self.assert_stopped_at_hover()

    def test_first_hold_fault_prevents_lift(self):
        self.hand.check_hold.side_effect = RuntimeError("未夹稳")
        with self.assertRaisesRegex(RuntimeError, "未夹稳"):
            self.pick()
        self.hand.grip.assert_called_once()
        self.hand.check_hold.assert_called_once()
        self.assertEqual(len(self.moves), 2)
        self.assertEqual(self.moves[-1][2], self.profiles["baseball"].z_mm - 5.)
        self.hand.release.assert_not_called()

    def test_stopped_after_closing_no_motion_or_release(self):
        self.hand.grip.side_effect = self.stop.set
        with self.assertRaises(InterruptedError):
            self.pick()
        self.hand.grip.assert_called_once()
        self.assertEqual(len(self.moves), 2)
        self.hand.release.assert_not_called()
        self.arm.__exit__.assert_called_once()
        self.hand.__exit__.assert_called_once()

    def test_feedback_fault_at_pick_depth(self):
        self.hand.grip.side_effect = RuntimeError("过流")
        with self.assertRaisesRegex(RuntimeError, "过流"):
            self.pick()
        self.assertEqual(len(self.moves), 2)
        self.hand.check_hold.assert_not_called()
        self.hand.release.assert_not_called()

    def test_hold_fault_stops_transfer(self):
        self.hand.check_hold.side_effect = [None, RuntimeError("保持异常")]
        with self.assertRaisesRegex(RuntimeError, "保持异常"):
            self.pick()
        self.assertEqual(len(self.moves), 3)
        self.assertEqual(self.moves[-1], self.moves[0])
        self.hand.release.assert_not_called()

    def test_final_hold_fault_blocks_release(self):
        self.hand.check_hold.side_effect = [None, None, RuntimeError("回位后保持异常")]
        with self.assertRaisesRegex(RuntimeError, "回位后保持异常"):
            self.pick()
        self.assert_direct_pick(self.moves)
        self.hand.release.assert_not_called()

    def test_transfer_error_never_releases_or_retries(self):
        def failed_move(pose):
            self.move(pose)
            if len(self.moves) == 4:
                raise TimeoutError("移动超时")
        self.arm.move.side_effect = failed_move
        with self.assertRaisesRegex(TimeoutError, "移动超时"):
            self.pick()
        self.assertEqual(len(self.moves), 4)
        self.hand.release.assert_not_called()

    def test_wrong_joints_on_return_never_release(self):
        def wrong_joint(pose):
            self.move(pose)
            if len(self.moves) == 4:
                self.state["joint_actual_position"][5] -= 360.
        self.arm.move.side_effect = wrong_joint
        with self.assertRaisesRegex(RuntimeError, "未松手"):
            self.pick()
        self.assertEqual(len(self.moves), 4)
        self.hand.release.assert_not_called()


if __name__ == "__main__":
    unittest.main()
