"""待机预连接、真实任务交接、后台计时和资源回收，使用离线设备。"""

import csv
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from tempfile import TemporaryDirectory
from threading import Event
from unittest import TestCase
from unittest.mock import Mock, patch

import arm_motion
import pick_ready
import pick_log
import test_auto_routes as scenarios
import test_arm_motion as hw


class ReadyTest(TestCase):
    def setUp(self):
        s = self.s = scenarios.TestAutoRoutes()
        self.addCleanup(s.doCleanups)
        s.setUp()
        self.prep = pick_ready.Preparation(s.connection)
        self.arm_pool = self.enterContext(ThreadPoolExecutor(max_workers=1))
        self.io_pool = self.enterContext(ThreadPoolExecutor(max_workers=1))
        self.link = Mock(error="")
        self.link.ready.return_value = True
        self.link.take.side_effect = s.connect
        self.make_hand = self.enterContext(patch.object(pick_ready,"HandStandby", return_value=self.link))
        self.addCleanup(self.prep.close)

    def start(self):
        self.prep.start(self.s.home,self.s.profiles["baseball"],self.arm_pool,self.io_pool)
        self.prep.arm_job.result(3)
        self.prep.hand_job.result(3)

    def task(self):
        task = self.s.task()
        task.standby = self.prep
        return task

    def test_open_and_close_without_motion_or_grip(self):
        self.assertFalse(self.prep.status()[0])
        self.start()
        self.assertEqual(self.prep.status()[:2],(True,True))
        self.assertTrue(self.s.connection.prepared())
        self.assertFalse(self.s.driver.moves)
        self.link.take.assert_not_called()
        self.s.hand.open.assert_not_called()
        self.s.hand.release.assert_not_called()
        self.link.error = "灵巧手断开"
        self.assertEqual(self.prep.status()[:2], (True,False))
        self.s.driver.valid = False
        self.assertFalse(self.prep.status()[0])
        self.prep.close()
        self.link.close.assert_called_once()
        self.assertFalse(self.prep.status()[1])

    def test_parallel_readiness_and_reuse(self):
        met = Event()
        original = self.s.driver.prepare_motion
        def arm():
            self.assertTrue(met.wait(2))
            original()
        self.s.driver.prepare_motion = arm
        self.link.prepare.side_effect = met.set
        self.start()
        self.start()
        self.s.factory.assert_called_once()
        self.link.prepare.assert_called_once()
        self.assertIn("同一连接", next(row[-1] for row in self.prep.rows() if row[0]=="断网停止保护"))
        self.assertFalse(self.s.driver.moves)

    def test_watchdog_failure_never_ready(self):
        self.s.driver.prepare_motion = Mock(side_effect=RuntimeError("模式不允许"))
        with self.assertRaisesRegex(RuntimeError, "模式不允许"):
            self.start()
        self.assertFalse(self.prep.status()[0])
        self.assertIn("模式不允许",self.prep.status()[3])
        self.assertFalse(self.s.driver.moves)
        self.link.take.assert_not_called()

    def test_away_from_home_allows_only_home(self):
        pose = (15.,*hw.START[1:])
        self.s.driver.point = arm_motion._Point(pose,hw.joints(pose))
        self.start()
        self.assertEqual(self.prep.status()[:2],(True,False))
        self.assertFalse(self.s.driver.moves)
        self.link.take.assert_not_called()

    def test_manual_shift_disarms_preview_without_writing_protection(self):
        self.start()
        pose = (15., *hw.START[1:])
        self.s.driver.point = arm_motion._Point(pose,hw.joints(pose))
        self.s.driver.prepare_motion = Mock(side_effect=AssertionError("轮询不能改保护"))
        self.prep.next_poll = 0.
        self.prep.poll(self.s.home,self.arm_pool)
        self.prep.probe.result(2)
        self.prep.poll(self.s.home,self.arm_pool)
        self.assertEqual(self.prep.status()[:2],(True,False))
        self.assertFalse(self.s.driver.moves)

    def test_automatic_same_link_and_offline_timing(self):
        s = self.s
        self.start()
        task=self.task()
        routes = task.prepare(s.camera(),{})
        self.assertFalse(s.driver.moves)
        self.link.take.assert_not_called()
        s.planner.reset_mock()
        folder = Path(self.enterContext(TemporaryDirectory()))
        speeds = (arm_motion.MotionSpeed(50,10,22,17,72,18,16,33),
                  arm_motion.MotionSpeed(40,12,22,17,45,9,16,33),3.)
        task = self.task()
        task.outbound_speed, task.return_speed, task.grip_speed = speeds
        errors = []
        task.log=pick_log.RunLog(folder,"",None,speeds,on_error=errors.append,automatic=True)
        task.automatic(routes)
        task.log.wait()
        self.assertFalse(errors)
        self.assertEqual(s.held,list(scenarios.auto.ORDER))
        self.link.take.assert_called_once()
        self.assertEqual(self.link.take.call_args.kwargs["speed"],3.)
        s.gripper.assert_not_called()
        s.factory.assert_called_once()
        s.planner.assert_not_called()
        s.hand.open.assert_called_once()
        with next(folder.glob("*.csv")).open("r",encoding="utf-8-sig",newline="") as f:
            rows = list(csv.DictReader(f))
        self.assertEqual(rows[0]["步骤"],"点击与调度")
        self.assertEqual(rows[-1]["类型"],"总计")
        self.assertEqual(rows[-1]["去程末端(mm/s²)"],"72")
        self.assertEqual(rows[-1]["上升(mm/s²)"],"33")
        prep=[r for r in rows if r["类型"]=="后台准备"]
        self.assertEqual(len(prep),6)
        self.assertTrue(all(r["累计(ms)"]=="" and r["结束时间"]<=rows[0]["开始时间"] for r in prep))
        self.assertAlmostEqual(sum(float(r["耗时(ms)"]) for r in rows if r["类型"]=="步骤"),
                               float(rows[-1]["耗时(ms)"]),places=3)
        self.assertEqual(len([r for r in rows if r["步骤"]=="4 实际移动和转腕"]),12)
        details = [r for r in rows if r["步骤"]=="装载预检和计算速度"]
        self.assertTrue(all("mm/s²" in r["说明"] and "°/s²" in r["说明"] for r in details))
        self.assertIn("16 mm/s²", details[1]["说明"])
        self.assertIn("33 mm/s²", details[2]["说明"])
        self.assertTrue(all(None not in row and None not in row.values() for row in rows))

    def test_second_task_renews_hand_after_take(self):
        self.start()
        self.prep.take(self.s.profiles["tennis"], self.s.stop)
        with self.assertRaises(RuntimeError):
            self.prep.take(self.s.profiles["pingpong"], self.s.stop)
        self.start()
        self.assertEqual(self.make_hand.call_count,2)
        self.s.factory.assert_called_once()

    def test_connection_change_replans_and_rearms(self):
        self.start()
        task = self.task()
        routes = task.prepare(self.s.camera(),{})
        self.s.planner.reset_mock()
        self.s.driver.valid = False
        driver = hw.Fake()
        self.s.driver = self.s.factory.return_value = driver
        driver.prepare_motion = Mock(wraps=driver.prepare_motion)
        self.s.hand.open.side_effect=lambda:self.assertTrue(driver.watchdog)
        task.automatic(routes)
        self.assertTrue(driver.watchdog)
        self.assertEqual(self.s.planner.call_count,3)

    def test_new_pose_cannot_use_old_path(self):
        self.start()
        task = self.task()
        routes = task.prepare(self.s.camera(),{})
        pose = (15., *hw.START[1:])
        self.s.driver.point = arm_motion._Point(pose,hw.joints(pose))
        with self.assertRaisesRegex(ValueError,"回到初始"):
            task.automatic(routes)
        self.assertFalse(self.s.driver.moves)
        self.link.take.assert_not_called()

    def test_cancelled_while_starting(self):
        started, finish = Event(),Event()
        def wait():
            started.set()
            self.assertTrue(finish.wait(3))
        self.link.prepare.side_effect = wait
        self.prep.start(self.s.home,self.s.profiles["tennis"],self.arm_pool,self.io_pool)
        self.assertTrue(started.wait(2))
        self.prep.cancel.set()
        finish.set()
        self.prep.close()
        self.assertFalse(self.s.driver.moves)
        self.link.take.assert_not_called()
        self.link.close.assert_called_once()
