"""使用模拟抓放流程检查实际生成的计时表，不连接相机和执行器。"""

import codecs
import csv
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest import TestCase
from unittest.mock import patch

import pick_log
import test_pick_task as workflow


class RunLogWorkflowTests(TestCase):
    def setUp(self):
        self.folder = Path(self.enterContext(TemporaryDirectory()))
        self.flow = workflow.WorkflowTests()
        self.addCleanup(self.flow.doCleanups)
        self.flow.setUp()
        self.errors = []
        self.now = 100.
        self.enterContext(patch.object(pick_log, "perf_counter", side_effect=lambda: self.now))

    def attach_log(self, *, home=False):
        task = self.flow.task
        speeds = task.outbound_speed, task.return_speed, task.grip_speed
        self.log = pick_log.RunLog(self.folder, "" if home else "棒球", None if home else 5,
                                   speeds, on_error=self.errors.append)
        task.log = self.log

    def read_steps(self, outcome):
        self.log.wait()
        self.assertEqual(self.errors, [])
        files = list(self.folder.glob("*.csv"))
        self.assertEqual(len(files), 1)
        with files[0].open("rb") as raw:
            self.assertEqual(raw.read(3), codecs.BOM_UTF8)
        with files[0].open(encoding="utf-8-sig", newline="") as stream:
            rows = list(csv.DictReader(stream))
        self.assertGreaterEqual(len(rows), 2)
        steps = [r for r in rows[:-1] if r["类型"] == "步骤"]
        self.details = [r for r in rows[:-1] if r["类型"] == "明细"]
        total = rows[-1]
        self.assertTrue(steps)
        self.assertEqual(total["类型"], "总计")
        self.assertEqual(total["步骤"], "总计")
        self.assertEqual(total["结果"], outcome)
        self.assertEqual(steps[0]["开始时间"], total["开始时间"])
        self.assertEqual(steps[-1]["结束时间"], total["结束时间"])
        elapsed = 0.
        for number, row in enumerate(steps, 1):
            self.assertEqual(int(row["序号"]), number)
            self.assertTrue(row["开始时间"] and row["结束时间"])
            if number > 1:
                self.assertEqual(steps[number - 2]["结束时间"], row["开始时间"])
            duration = float(row["耗时(ms)"])
            self.assertGreaterEqual(duration, 0)
            elapsed += duration
            self.assertAlmostEqual(float(row["累计(ms)"]), elapsed, places=3)
        self.assertAlmostEqual(float(total["耗时(ms)"]), elapsed, places=3)
        self.assertAlmostEqual(elapsed, (self.now - 100.) * 1000, places=3)
        return steps, total

    def test_pick_reports_each_motion_and_grip_separately(self):
        self.attach_log()

        # 让四段机械臂运动和三指收紧用时不同，便于发现计时错位。
        def move(pose):
            self.flow.move(pose)
            self.now += len(self.flow.moves) / 8

        def grip():
            self.now += 1.5
            return self.flow.grip()

        self.flow.arm.move.side_effect = move
        self.flow.hand.grip.side_effect = grip
        self.flow.pick()
        rows, total = self.read_steps("完成")
        expected = ["连接机械臂", "规划抓取路径", "连接灵巧手", "张开三指", "去程移动",
                    "垂直下降", "收紧三指", "垂直抬起", "回程移动", "松手"]
        self.assertEqual([r["步骤"] for r in rows if r["步骤"] in expected], expected)
        self.assertTrue(all((r["球种"], r["格号"]) == ("棒球", "5") for r in rows))
        speeds = ("去程末端(mm/s)", "去程转腕(°/s)", "回程末端(mm/s)", "回程转腕(°/s)", "三指收紧(°/s)")
        self.assertEqual([float(total[k]) for k in speeds], [7., 5., 48., 12., .8])
        durations = {r["步骤"]: float(r["耗时(ms)"]) for r in rows}
        self.assertEqual([durations[s] for s in expected[4:9]], [125, 250, 1500, 375, 500])

    def test_unconfirmed_return_is_not_reported_as_success(self):
        self.attach_log()
        self.flow.missed()
        rows, _ = self.read_steps("未确认抓稳")
        names = [row["步骤"] for row in rows]
        self.assertLess(names.index("回程移动"), names.index("松手"))
        self.flow.hand.release.assert_called_once_with()

    def test_motion_breakdown_follows_each_step_without_inflating_total(self):
        self.attach_log()
        def move(pose):
            self.flow.move(pose)
            record = self.flow.arm.timing
            record("1 检查停稳和起点",self.now,self.now+.010,"")
            record("2 断网自动停止保护",None,None,"本次连接已设置，跳过")
            record("3 复查控制器状态",self.now+.010,self.now+.015,"")
            record("发令至检测起动",self.now+.015,self.now+.025,"")
            record("4 实际移动和转腕",self.now+.025,self.now+.225,"反馈采样估计")
            record("5 等待停稳和核对到位",self.now+.225,self.now+.250,"")
            self.now += .25
        self.flow.arm.move.side_effect = move
        self.flow.pick()
        steps, total = self.read_steps("完成")
        with next(self.folder.glob("*.csv")).open(encoding="utf-8-sig",newline="") as f:
            rows = [r for r in csv.DictReader(f) if r["类型"]=="机械臂明细"]
        self.assertEqual(len(rows),24)
        for index,r in enumerate(rows):
            self.assertEqual(r["所属动作"],steps[int(r["所属步骤序号"])-1]["步骤"])
            self.assertEqual((r["球种"],r["格号"]),("棒球","5"))
            self.assertEqual(r["耗时(ms)"],["10.0","","5.0","10.0","200.0","25.0"][index%6])
        self.assertEqual(float(total["耗时(ms)"]),1000.)

    def test_overcurrent_on_release_keeps_original_error_and_timing(self):
        self.attach_log()
        reason = "电流达到保护上限，三指电流 [171, 263, 0] mA，停止加载。"

        def release():
            self.now += .125
            # 子进程延后上报，表中应记录发令时刻，不重复计算所处步骤的耗时。
            self.flow.hand.trace(self.now - .0625, "松手发令", "第 2 指")
            self.flow.hand.error = reason
            self.flow.stop.set()
            raise RuntimeError(reason)

        self.flow.hand.release.side_effect = release
        with self.assertRaisesRegex(RuntimeError, "263"):
            self.flow.pick()
        rows, total = self.read_steps("中止")
        self.assertEqual(rows[-1]["步骤"], "松手")
        self.assertEqual(float(rows[-1]["耗时(ms)"]), 125.)
        first = next(row for row in self.details if row["步骤"] == "松手发令")
        self.assertEqual(float(first["累计(ms)"]), 62.5)
        self.assertEqual(first["耗时(ms)"], "")
        self.assertIn(reason, total["说明"])
        self.flow.hand.release.assert_called_once_with()

    def test_manual_stop_does_not_log_future_moves(self):
        self.attach_log()

        def stop(_pose):
            self.now += .25
            self.flow.stop.set()
            raise InterruptedError("已请求停止。")

        self.flow.arm.move.side_effect = stop
        with self.assertRaises(InterruptedError):
            self.flow.pick()
        rows, _ = self.read_steps("已停止")
        self.assertEqual(rows[-1]["步骤"], "去程移动")
        self.assertEqual(float(rows[-1]["耗时(ms)"]), 250.)
        self.flow.hand.grip.assert_not_called()
        self.flow.hand.release.assert_not_called()

    def test_home_only_records_two_segments_without_ball(self):
        self.attach_log(home=True)
        self.flow.state["actual_position"] = [42., 178., 72., 180., 0., 90.]
        self.flow.camera.return_value = workflow.scene(None)

        def move(pose):
            self.flow.move(pose)
            self.now += .5

        self.flow.arm.move.side_effect = move
        self.flow.task.home_only()
        rows, _ = self.read_steps("完成")
        self.assertEqual([float(r["耗时(ms)"]) for r in rows if r["步骤"] == "回位移动"], [500., 500.])
        self.assertTrue(all(not r["球种"] and not r["格号"] for r in rows))
        self.flow.gripper_factory.assert_not_called()
