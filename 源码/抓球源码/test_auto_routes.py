"""离线贯通自动抓取、路径规划和真实 Arm 队列。仅控制器、相机、灵巧手和标定输入为模拟。"""

from dataclasses import replace
from threading import Event
from types import SimpleNamespace
from unittest.mock import MagicMock, Mock, patch
from pathlib import Path
from tempfile import TemporaryDirectory
import csv
import unittest

import arm_motion as motion
import pick_auto as auto
import pick_task as manual
from pick_log import RunLog
from ball_vision import Ball, Scene
import test_arm_motion as hardware


class TestAutoRoutes(unittest.TestCase):
    def setUp(self):
        self.enterContext(patch("socket.create_connection", side_effect=AssertionError("禁止联网")))
        self.enterContext(patch.object(motion.C, "CDLL", side_effect=AssertionError("禁止加载控制器")))
        self.driver = hardware.Fake()
        self.driver.inverse = Mock(wraps=self.driver.inverse)
        self.factory = self.enterContext(patch.object(motion, "_Controller", return_value=self.driver))
        self.connection = motion.ArmConnection()
        self.addCleanup(self.connection.close)
        self.home = hardware.home()
        self.profiles = {name: SimpleNamespace(current_tool_id=2, current_user_id=1, z_mm=z, ball=name)
                         for name,z in zip(auto.ORDER,(75.,74.,63.))}
        self.session = SimpleNamespace(
            table=lambda: [(70,70),(35,105),(105,105),(35,35),(105,35)], check=Mock(),
            result=dict(model="three_finger_center", offset_rank=3, current_tool_id=2,
                        current_user_id=1, max_mm=1., check_mm=2., tcp_to_center_tool_mm=[0.,0.,80.],
                        matrix_mm=[[1.,0.,260.],[0.,1.,40.],[0.,0.,1.]],
                        reference_pose=[260.,40.,80.,180.,0.,45.]))
        self.enterContext(patch.object(manual,"load_home",return_value=self.home))
        self.enterContext(patch.object(manual,"load_profiles",return_value=self.profiles))
        self.balls = {name:Ball((0,0),(),(x,y),(260+x,40+y),.96,True,True,cell)
                      for name,(x,y,cell) in zip(auto.ORDER,((0,140,1),(140,140,3),(0,0,7)))}
        self.clock = 100.
        for module in (auto,manual):
            self.enterContext(patch.object(module,"monotonic",lambda:self.clock))
        self.stop = Event()
        self.enterContext(patch.object(self.stop,"wait",side_effect=lambda _:self.stop.is_set()))
        self.hand = MagicMock()
        self.hand.error = None
        self.hand.__enter__.return_value = self.hand
        self.hand.next_ball.side_effect = self.switch
        self.hand.grip.side_effect = self.grip
        self.hand.release.side_effect = self.release
        self.gripper = self.enterContext(patch.object(auto,"Gripper",side_effect=self.connect))
        self.planner = self.enterContext(patch.object(auto,"plan_route",wraps=manual.plan_route))
        self.selected = None
        self.held = []
        self.retry = None

    def task(self):
        speeds = (motion.MotionSpeed(60,10,22,17),motion.MotionSpeed(30,6,22,17),3.)
        return auto.Automatic("模拟标定",self.home,self.session,self.profiles,speeds,
                              self.stop,Mock(),self.camera,connection=self.connection)

    def camera(self):
        self.clock += .1
        self.assertLess(self.clock,200.,"模拟画面未收敛")
        return Scene(self.clock,None,dict(self.balls),())

    def connect(self, profile, *args, **kwargs):
        self.switch(profile)
        return self.hand

    def switch(self, profile):
        self.selected = profile.ball

    def grip(self):
        self.held.append(self.selected)
        if self.selected == self.retry and self.held.count(self.selected) == 1:
            return dict(missed=True,reason="受阻不足三指")
        return dict(angle_mismatch=False,stable_fingers=(1,2,3))

    def release(self):
        self.assertEqual(self.driver.point.pose, hardware.START)
        if self.selected != self.retry or self.held.count(self.selected) > 1:
            del self.balls[self.selected]

    def shift(self, name, delta):
        b = self.balls[name]
        self.balls[name] = replace(b, table_xy=(b.table_xy[0]+delta,b.table_xy[1]),
                                    arm_xy=(b.arm_xy[0]+delta,b.arm_xy[1]))

    def prepare(self):
        routes = self.task().prepare(self.camera(), {})
        self.assertEqual(set(routes),set(auto.ORDER))
        self.assertGreater(self.driver.inverse.call_count,0)
        self.assertFalse(self.driver.moves)
        self.gripper.assert_not_called()
        self.driver.inverse.reset_mock()
        self.planner.reset_mock()
        return routes

    def check_retry(self, retry):
        routes = self.prepare()
        self.retry = retry
        # 点击前球心在三毫米内变化，且手臂的实测起点存在轻微波动。
        self.shift(retry, 2.9)
        jitter = (.2,*hardware.START[1:])
        self.driver.point = motion._Point(jitter,hardware.joints(jitter))
        self.task().automatic(routes)
        order = [*auto.ORDER,retry]
        self.assertEqual(self.held,order)
        self.assertEqual([p for p,v in self.driver.moves],
                         [p for name in order for p in routes[name].plan.points()])
        self.assertEqual([v for _,v in self.driver.moves][1::4], [22.]*4)
        self.assertEqual([v for _,v in self.driver.moves][2::4], [17.]*4)
        self.assertEqual(self.hand.release.call_count,4)
        self.hand.open.assert_called_once()
        self.factory.assert_called_once()
        self.gripper.assert_called_once()
        self.planner.assert_not_called()
        self.driver.inverse.assert_not_called()

    def test_retry_baseball(self):
        self.check_retry("baseball")

    def test_retry_tennis(self):
        self.check_retry("tennis")

    def test_retry_pingpong(self):
        self.check_retry("pingpong")

    def test_one_log_all_rounds_including_unknown_motion_times(self):
        routes = self.prepare()
        self.retry = "tennis"
        task = self.task()
        folder = Path(self.enterContext(TemporaryDirectory()))
        errors = []
        speeds = task.outbound_speed, task.return_speed, task.grip_speed
        task.log = RunLog(folder,"",None,speeds,on_error=errors.append,automatic=True)
        task.automatic(routes)
        task.log.wait()
        self.assertFalse(errors)
        log, = folder.glob("*.csv")
        with log.open("r",encoding="utf-8-sig",newline="") as stream:
            rows = list(csv.DictReader(stream))
        self.assertEqual(rows[-1]["类型"],"总计")
        self.assertEqual(sum(row["步骤"]=="连接灵巧手" for row in rows),1)
        measured = [r for r in rows if r["步骤"]=="4 实际移动和转腕"]
        self.assertEqual([(r["轮次"],r["球种"],r["格号"]) for r in measured],
                         [p for p in [("1","棒球","1"),("1","网球","3"),("1","乒乓球","7"),
                                      ("2","网球","3")] for _ in range(4)])
        # 模拟控制器瞬间跳到终点，不能把调用时间冒充成运动时间。
        self.assertTrue(all(r["耗时(ms)"]=="" and r["结果"]=="无法确定" for r in measured))
        self.assertEqual([r["所属动作"] for r in measured],
                         ["去程移动","垂直下降","垂直抬起","回程移动"]*4)

    def test_uncertain_attempts_keep_their_own_reason_and_continue_only_after_release(self):
        routes = self.prepare()
        self.retry = "tennis"
        reasons = dict(zip(auto.ORDER, ("受阻不足三指", "第 2 指未确认受阻", "收紧后复核未通过")))

        def grip():
            self.assertEqual(len(self.held), self.hand.release.call_count)
            self.held.append(self.selected)
            if len(self.held) <= 3:
                return dict(missed=True, reason=reasons[self.selected], angles_deg=(20., 11., 17.))
            return dict(angle_mismatch=False, stable_fingers=(1, 2, 3))

        self.hand.grip.side_effect = grip
        task = self.task()
        folder = Path(self.enterContext(TemporaryDirectory()))
        errors = []
        speeds = task.outbound_speed, task.return_speed, task.grip_speed
        task.log = RunLog(folder,"",None,speeds,on_error=errors.append,automatic=True)
        result = task.automatic(routes)
        task.log.wait()
        self.assertFalse(errors)
        self.assertIn("3 次未确认抓稳", result)
        self.assertEqual(self.held, [*auto.ORDER, "tennis"])
        self.assertEqual(self.hand.release.call_count, 4)
        self.hand.open.assert_called_once()
        self.gripper.assert_called_once()
        self.assertEqual([p for p, v in self.driver.moves],
                         [p for name in self.held for p in routes[name].plan.points()])
        self.driver.inverse.assert_not_called()
        log, = folder.glob("*.csv")
        with log.open("r", encoding="utf-8-sig", newline="") as stream:
            rows = list(csv.DictReader(stream))
        recovered = [r for r in rows if r["步骤"] == "未确认抓稳回位完成"]
        self.assertEqual([(r["轮次"], r["球种"], r["格号"]) for r in recovered],
                         [("1", "棒球", "1"), ("1", "网球", "3"), ("1", "乒乓球", "7")])
        for row, reason in zip(recovered, reasons.values()):
            self.assertIn(reason, row["说明"])
            self.assertIn("回到初始位置并松手", row["说明"])

    def test_recovery_controller_fault_does_not_release_or_advance(self):
        routes = self.prepare()
        self.retry = "tennis"
        def check_mode():
            if self.held == ["baseball", "tennis"]:
                raise RuntimeError("控制器保护中止")
        self.driver.check_mode.side_effect = check_mode
        with self.assertRaisesRegex(RuntimeError, "控制器保护中止"):
            self.task().automatic(routes)
        self.assertEqual(self.held, ["baseball", "tennis"])
        self.hand.release.assert_called_once()
        self.assertEqual(self.driver.point.pose, routes["tennis"].plan.pick)
        self.assertEqual(len(self.driver.moves), 6)

    def test_mode_fault_received_during_release_stops_before_next_departure(self):
        routes = self.prepare()
        self.driver.check_mode.side_effect = [None,None, RuntimeError("控制器报警")]
        with self.assertRaisesRegex(RuntimeError,"控制器报警"):
            self.task().automatic(routes)
        self.assertEqual(self.held,["baseball"])
        self.assertEqual(len(self.driver.moves),4)

    def test_recheck_if_target_moves_during_controller_read(self):
        routes = self.prepare()
        def move_ball():
            if self.driver.check_mode.call_count==2:
                self.shift("baseball",4.)
        self.driver.check_mode.side_effect = move_ball
        original = routes["baseball"]
        self.task().automatic(routes)
        self.assertEqual(self.held,list(auto.ORDER))
        self.planner.assert_called_once()
        self.assertNotEqual(original.center,routes["baseball"].center)
        self.assertEqual(self.driver.moves[0][0],routes["baseball"].plan.hover)

    def test_repeated_misses_recheck_board_in_size_order_after_transient_empty(self):
        routes = self.prepare()
        remaining = {"baseball":2, "tennis":1, "pingpong":3}
        hidden = 0

        def grip():
            self.held.append(self.selected)
            if remaining[self.selected]:
                return dict(missed=True, reason="受阻不足三指")
            return dict(angle_mismatch=False, stable_fingers=(1,2,3))

        def release():
            nonlocal hidden
            self.assertEqual(self.driver.point.pose, hardware.START)
            if remaining[self.selected]:
                remaining[self.selected] -= 1
            else:
                del self.balls[self.selected]
            # 每轮最后一球松手后，前几张图暂时没有球，随后才看清全部遗漏。
            if self.selected == "pingpong" and self.balls:
                hidden = auto.MIN_FRAMES - 1

        def camera():
            nonlocal hidden
            view = self.camera()
            if hidden:
                hidden -= 1
                return replace(view, balls={})
            return view

        self.hand.grip.side_effect = grip
        self.hand.release.side_effect = release
        task = self.task()
        task.camera = camera
        task.automatic(routes)
        order = ["baseball","tennis","pingpong","baseball","tennis","pingpong",
                 "baseball","pingpong","pingpong"]
        self.assertEqual(self.held, order)
        self.assertFalse(self.balls)
        self.assertEqual(self.hand.release.call_count, len(order))
        self.assertEqual([p for p,v in self.driver.moves],
                         [p for name in order for p in routes[name].plan.points()])
        self.gripper.assert_called_once()
        self.hand.open.assert_called_once()
        self.driver.inverse.assert_not_called()
        self.planner.assert_not_called()

    def test_pre_release_and_duplicate_empty_frames_cannot_clear_board(self):
        board = auto.BoardCheck(self.clock)
        empty = Scene(self.clock-.1,None,{},())
        with self.assertRaises(auto.PendingFrame):
            board(empty)
        newer = replace(empty, at=self.clock)
        for _ in range(auto.MIN_FRAMES + 2):
            with self.assertRaises(auto.PendingFrame):
                board(newer)
        # 只有连续新帧才有效。旧空帧或同一空帧重复读取都不能计入。
        for i in range(auto.MIN_FRAMES - 1):
            self.clock += .1
            view = replace(empty,at=self.clock)
            if i < auto.MIN_FRAMES - 2:
                with self.assertRaises(auto.PendingFrame):
                    board(view)
            else:
                self.assertEqual(board(view)[1], ())

    def test_locked_or_faulty_frames_reset_empty_confirmation(self):
        for invalid in (dict(locked=True), dict(issues=("画面被遮挡",))):
            with self.subTest(invalid=invalid):
                board = auto.BoardCheck(self.clock)
                for _ in range(auto.MIN_FRAMES-1):
                    with self.assertRaises(auto.PendingFrame):
                        board(replace(self.camera(),balls={}))
                for _ in range(auto.MIN_FRAMES+1):
                    with self.assertRaises(auto.PendingFrame):
                        board(replace(self.camera(),balls={},**invalid))
                for _ in range(auto.MIN_FRAMES-1):
                    with self.assertRaises(auto.PendingFrame):
                        board(replace(self.camera(),balls={}))
                # 空帧之后重新检测到三球，应等待稳定后给出三球顺序。
                for _ in range(auto.MIN_FRAMES-1):
                    with self.assertRaises(auto.PendingFrame):
                        board(self.camera())
                self.assertEqual(board(self.camera())[1], auto.ORDER)

    def test_cumulative_three_mm_after_home_only_replans_one_ball(self):
        routes = self.prepare()
        self.shift("tennis",2.)
        def after_release():
            self.release()
            if self.selected == "baseball":
                self.shift("tennis",1.)
        self.hand.release.side_effect = after_release
        self.task().automatic(routes)
        self.assertEqual(self.held,list(auto.ORDER))
        self.assertEqual([c.args[4] for c in self.planner.call_args_list],["tennis"])
        self.assertGreater(self.driver.inverse.call_count,0)
        self.assertEqual([p for p,v in self.driver.moves],
                         [p for name in auto.ORDER for p in routes[name].plan.points()])

    def test_cancel_on_release_cannot_start_next_move(self):
        routes = self.prepare()
        self.hand.release.side_effect = self.stop.set
        with self.assertRaises(InterruptedError):
            self.task().automatic(routes)
        self.assertEqual(self.held,["baseball"])
        self.assertEqual([p for p,v in self.driver.moves],list(routes["baseball"].plan.points()))
        self.hand.next_ball.assert_not_called()
        self.driver.inverse.assert_not_called()

    def test_reconnect_discards_every_cached_inverse_solution(self):
        routes = self.prepare()
        self.driver.valid = False
        self.driver = self.factory.return_value = hardware.Fake()
        self.driver.inverse = Mock(wraps=self.driver.inverse)
        self.task().automatic(routes)
        self.assertEqual(self.held,list(auto.ORDER))
        self.assertEqual([c.args[4] for c in self.planner.call_args_list],list(auto.ORDER))
        self.assertGreater(self.driver.inverse.call_count,0)
        self.assertEqual(self.factory.call_count,2)
