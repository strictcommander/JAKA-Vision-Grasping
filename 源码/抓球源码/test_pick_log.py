"""只在测试临时目录验证后台写表、轮换和出错时保留原表。"""
import csv
from datetime import datetime, timedelta
from pathlib import Path
from tempfile import TemporaryDirectory
from threading import Event
from arm_motion import MotionSpeed
from unittest import TestCase
from unittest.mock import patch

import pick_log


class FileTests(TestCase):
    def setUp(self):
        self.folder = Path(self.enterContext(TemporaryDirectory())) / "运行日志"
        self.errors = []

    def begin(self, i):
        speed = MotionSpeed(linear=42., wrist=3., down=10., up=10.)
        log = pick_log.RunLog(self.folder, "网球", i, (speed, speed, 2.), on_error=self.errors.append)
        log.wall = datetime(2026,12,25,23,59,59) + timedelta(seconds=i-1)
        log.start()
        log.step("连接灵巧手")
        return log

    def save(self, i):
        log = self.begin(i)
        log.finish("完成", str(i))
        log.wait()

    def read(self, n):
        with (self.folder / pick_log.SLOTS[n-1]).open(encoding="utf-8-sig",newline="") as f:
            return list(csv.DictReader(f))

    def automatic(self, i):
        out = MotionSpeed(linear=120., wrist=18., down=21., up=10.)
        back = MotionSpeed(linear=85., wrist=15., down=10., up=29.)
        log = pick_log.RunLog(self.folder, "", None, (out, back, 5.),
                              on_error=self.errors.append, automatic=True)
        log.wall = datetime(2026,12,25,23,59,59) + timedelta(seconds=i-1)
        log.start()
        log.step("连接灵巧手")
        return log

    def test_automatic_rounds_stay_in_one_file_with_each_event_tagged(self):
        log = self.automatic(1)
        rounds = ((("棒球", 7), ("网球", 3), ("乒乓球", 9)), (("棒球", 6), ("乒乓球", 9)))
        expected = []
        for number, balls in enumerate(rounds, 1):
            for ball, cell in balls:
                log.step("核对下一球")
                log.select_ball(number, ball, None)
                log.step("核对球位和路线")
                log.select_ball(number, ball, cell)
                log.step("收紧三指")
                log.event("收紧反馈", ball)
                log.step("松手")
                expected.append((str(number), ball, str(cell)))
            log.step("复查九宫格")
            log.select_ball(number, "", None)
        log.step("结束自动抓取")
        log.finish("完成", "两轮五次")
        log.wait()
        self.assertFalse(self.errors)
        self.assertEqual(len(list(self.folder.iterdir())), 1)
        rows = self.read(1)
        self.assertTrue(all(row["任务"] == "自动抓取" for row in rows))
        for step in ("收紧三指", "收紧反馈", "松手"):
            self.assertEqual([(r["轮次"], r["球种"], r["格号"]) for r in rows if r["步骤"] == step],
                             expected)
        self.assertEqual([(r["轮次"], r["球种"], r["格号"]) for r in rows if r["步骤"] == "复查九宫格"],
                         [("1", "", ""), ("2", "", "")])
        self.assertEqual([(r["轮次"], r["球种"], r["格号"]) for r in rows if r["类型"] == "总计"],
                         [("", "", "")])
        columns = ("去程末端(mm/s)", "去程转腕(°/s)", "回程末端(mm/s)", "回程转腕(°/s)",
                   "三指收紧(°/s)", "下降(mm/s)", "上升(mm/s)")
        self.assertEqual([float(rows[-1][k]) for k in columns], [120.,18.,85.,15.,5.,21.,29.])

    def test_aborted_automatic_round_keeps_fault_on_current_ball(self):
        log = self.automatic(1)
        log.step("松手")
        log.select_ball(2, "网球", 8)
        log.event("松手异常", "第 2 指，263 mA")
        log.finish("中止", "电流达到保护上限")
        log.wait()
        self.assertFalse(self.errors)
        fault, event, total = self.read(1)[-3:]
        for row in (fault, event):
            self.assertEqual((row["轮次"],row["球种"],row["格号"]), ("2","网球","8"))
        self.assertEqual((fault["结果"], total["结果"]), ("中止", "中止"))
        self.assertIn("263", event["说明"])
        self.assertEqual(total["球种"], "")

    def test_legacy_and_automatic_logs_share_three_slots(self):
        self.folder.mkdir()
        # 固定旧版表格样例，避免测试随新版表头一起变动。
        old = ("序号", "步骤", "开始时间", "结束时间", "耗时(ms)", "累计(ms)", "结果", "说明",
               "类型", "任务", "球种", "格号", "去程末端(mm/s)", "去程转腕(°/s)",
               "回程末端(mm/s)", "回程转腕(°/s)", "三指收紧(°/s)")
        for name, order in zip(pick_log.SLOTS, (3,1,2)):
            stamp = f"2026-12-24 12:00:0{order}.000000"
            with (self.folder / name).open("w", encoding="utf-8-sig", newline="") as stream:
                writer = csv.writer(stream)
                writer.writerow(old)
                for step in ("点击与调度", "总计"):
                    writer.writerow([1, step, stamp, stamp, 0, 0, "完成", f"旧{order}",
                                     "步骤" if step != "总计" else "总计", "抓球", "网球", 7,
                                     20, 5, 20, 5, 2])
        for i, expected in enumerate((("旧3","1","旧2"), ("旧3","1","2"),
                                      ("3","1","2"), ("3","4","2")), 1):
            if i % 2:
                log = self.automatic(i)
                for number in (1,2):
                    log.step("收紧三指")
                    log.select_ball(number,"棒球",5)
                log.finish("完成", str(i))
                log.wait()
            else:
                self.save(i)
            self.assertFalse(self.errors)
            self.assertEqual({p.name for p in self.folder.iterdir()}, set(pick_log.SLOTS))
            self.assertEqual(tuple(self.read(n)[-1]["说明"] for n in (1,2,3)), expected)

    def test_three_slots_rotate_by_recorded_start_not_file_time(self):
        self.folder.mkdir()
        custom = self.folder / "另存的抓球日志.csv"
        custom.write_text("保留",encoding="utf-8")
        for i in range(1, 8):
            if i == 4:
                (self.folder / pick_log.SLOTS[0]).touch()
            self.save(i)
            latest = [int(self.read(n)[-1]["格号"]) for n in range(1,min(i,3)+1)]
            self.assertEqual(sorted(latest), list(range(max(1, i-2),i+1)))
            self.assertEqual(len(list(self.folder.iterdir())), min(i,3)+1)
        self.assertEqual(custom.read_text(encoding="utf-8"), "保留")
        self.assertFalse(self.errors)

    def test_timing_and_details_are_separate_in_one_sheet(self):
        log = self.begin(1)
        log.hand_event(log.start_time+.001, "松手异常", "第 2 指，263 mA")
        log.hand_event(log.start_time+.0005, "松手前反馈", "三指")
        log.finish("中止", "错误")
        log.wait()
        rows = self.read(1)
        self.assertEqual([r["类型"] for r in rows], ["步骤", "步骤", "明细", "明细", "总计"])
        self.assertEqual([r["步骤"] for r in rows[2:4]], ["松手前反馈","松手异常"])
        self.assertTrue(all(not r["耗时(ms)"] for r in rows[2:4]))
        self.assertEqual(rows[3]["说明"], "第 2 指，263 mA")

    def test_slow_storage_does_not_block_control(self):
        entered, release = Event(), Event()
        original = pick_log._destination
        def slow(folder):
            entered.set()
            release.wait(4)
            return original(folder)
        with patch.object(pick_log, "_destination", slow):
            log = self.begin(1)
            log.finish("完成", "1")
            try:
                self.assertTrue(entered.wait(2))
                self.assertTrue(log.writer.is_alive())
                self.assertFalse(list(self.folder.glob("*.csv")))
            finally:
                release.set()
                log.wait()
        self.assertEqual(self.read(1)[-1]["说明"], "1")

    def test_failed_replace_preserves_all_three_and_reports_error(self):
        for i in range(1,4):
            self.save(i)
        with patch.object(Path,"replace",side_effect=PermissionError("表格被占用")):
            self.save(4)
        self.assertIn("表格被占用",self.errors[0])
        self.assertEqual([self.read(n)[-1]["说明"] for n in (1,2,3)],["1","2","3"])
        self.assertEqual(len(list(self.folder.iterdir())),3)

    def test_unknown_file_is_untouched(self):
        self.folder.mkdir()
        path = self.folder / pick_log.SLOTS[0]
        path.write_text("其他试验",encoding="utf-8")
        self.save(1)
        self.assertIn("未覆盖", self.errors[0])
        self.assertEqual(path.read_text(encoding="utf-8"),"其他试验")
