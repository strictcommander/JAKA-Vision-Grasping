"""抓球、回位共用十个日志文件。控制线程只计时和入队，后台写完才替换最老的一份。"""

import csv
from datetime import datetime, timedelta
from pathlib import Path
from queue import SimpleQueue
from tempfile import NamedTemporaryFile
from threading import Lock, Thread
from time import perf_counter


OLD_HEADER = ("序号", "步骤", "开始时间", "结束时间", "耗时(ms)", "累计(ms)", "结果", "说明",
          "类型", "任务", "球种", "格号", "去程末端(mm/s)", "去程转腕(°/s)",
          "回程末端(mm/s)", "回程转腕(°/s)", "三指收紧(°/s)")
TIMING_HEADER = (*OLD_HEADER, "下降(mm/s)", "上升(mm/s)", "轮次", "所属步骤序号", "所属动作")
HEADER = (*TIMING_HEADER, "去程末端(mm/s²)", "去程转腕(°/s²)", "回程末端(mm/s²)",
          "回程转腕(°/s²)", "下降(mm/s²)", "上升(mm/s²)")
SLOTS = tuple(f"抓球日志_{n}.csv" for n in range(1, 11))
_writer_lock = Lock()


def _destination(folder):
    # 沿用旧版 1 到 3 号文件，先补空位，十份写满后按表内开始时间轮换。
    saved = []
    for name in SLOTS:
        path = folder / name
        if path.is_symlink():
            raise ValueError(f"{name} 是链接，未覆盖。")
        if not path.exists():
            return path
        with path.open("r", encoding="utf-8-sig", newline="") as f:
            rows = csv.reader(f)
            header = next(rows, [])
            first = next(rows, [])
            if (tuple(header) not in (OLD_HEADER, TIMING_HEADER, HEADER) or len(first) != len(header)
                    or first[0:2] != ["1", "点击与调度"]):
                raise ValueError(f"{name} 不是本程序的运行日志，未覆盖。")
            saved.append((datetime.fromisoformat(first[2]), path))
    return min(saved)[1]


class RunLog:
    def __init__(self, folder, ball, cell, speeds, *, on_error, clicked=None, automatic=False):
        self.folder = Path(folder)
        self.on_error = on_error
        out, back, close = speeds
        pick = automatic or ball
        self.info = ("自动抓取" if automatic else "抓球" if ball else "回位", ball, cell,
                     out.linear if pick else "", out.wrist if pick else "",
                     back.linear, back.wrist, close if pick else "")
        self.base = (*self.info, out.down, back.up, "")
        self.accels = (out.linear_accel if pick else "", out.wrist_accel if pick else "",
                       back.linear_accel, back.wrist_accel, out.down_accel, back.up_accel)
        self.prepared = ()
        self.current = self.base
        now = perf_counter()
        self.start_time = now if clicked is None else clicked
        self.wall = datetime.now() - timedelta(seconds=now-self.start_time)
        self.previous = ("点击与调度", self.start_time, "")
        self.queue = SimpleQueue()
        self.writer = Thread(target=self._write, name="抓球日志", daemon=False)

    def start(self):
        self.writer.start()

    def preparation(self, rows):
        self.prepared = tuple(rows)

    def select_ball(self, round_no, ball, cell):
        self.current = (self.base[0], ball, cell, *self.base[3:-1], round_no)

    def step(self, name, detail=""):
        now = perf_counter()
        last, since, note = self.previous
        self.queue.put(("步骤", last, since, now, "完成", note, self.current))
        self.previous = (name, now, detail)

    def hand_event(self, at, event, detail):
        # 子进程也使用同一个高精度时钟。使用事件发生时刻，不用收到消息的时刻。
        self.queue.put(("明细", event, at, at, "", detail, self.current))

    def motion(self, label, start, end, note):
        # 与整段动作共用时钟。未捕获运动起止的空值不能按零耗时统计。
        self.queue.put(("机械臂明细", label, start, end, "", note, self.current))

    def event(self, event, detail=""):
        self.hand_event(perf_counter(), event, detail)

    def finish(self, status, detail):
        end = perf_counter()
        name, since, note = self.previous
        failed = status in ("中止", "已停止")
        if failed:
            note = "  ".join(filter(None, (note, detail)))
        self.queue.put(("步骤", name, since, end, status if failed else "完成", note, self.current))
        self.queue.put(("总计", "总计", self.start_time, end, status, detail, self.base))

    def wait(self):
        self.writer.join()

    def _time(self, at):
        return (self.wall + timedelta(seconds=at-self.start_time)).isoformat(" ", timespec="microseconds")

    def _rows(self, stream):
        writer = csv.writer(stream)
        writer.writerow(HEADER)
        number = 0
        events = []
        motion = []
        while True:
            kind, name, start, end, status, note, info = self.queue.get()
            if kind == "机械臂明细":
                motion.append((name, start, end, note, info))
                continue
            if kind == "明细":
                events.append((start, name, note, info))
                continue
            if kind == "步骤":
                number += 1
            if kind == "总计":
                # 准备可并行，也可能跨过点击时刻。单列起止时间，不纳入点击后的总计。
                for label, a, b, result, detail in self.prepared:
                    writer.writerow(("", label, self._time(a), self._time(b), round((b-a)*1000,3),
                                     "", result, detail, "后台准备", *self.base, "", "", *self.accels))
                # 主表连续排列，明细按发生时刻排列，不把它们重复计入步长。
                for at, event, detail, fields in sorted(events, key=lambda item: item[0]):
                    writer.writerow(("", event, self._time(at), "", "",
                                     round((at-self.start_time)*1000, 3), "", detail, "明细", *fields, "", "", *self.accels))
            # 在相同的微秒刻度上相减，使逐步求和与总计一致。
            start_us = round((start-self.start_time)*1e6)
            end_us = round((end-self.start_time)*1e6)
            writer.writerow((number if kind == "步骤" else "", name, self._time(start), self._time(end),
                             (end_us-start_us)/1000, end_us/1000, status, note, kind, *info, "", "", *self.accels))
            # 机械臂明细紧跟所属步骤。明细不参与总时长相加。
            for label, a, b, detail, fields in motion:
                result = ""
                if a is None or b is None:
                    timing = ("", "", "", "")
                    result = "跳过" if "跳过" in detail or detail.startswith("未执行") else "无法确定"
                else:
                    t0 = round((a-self.start_time)*1e6)
                    t1 = round((b-self.start_time)*1e6)
                    timing = (self._time(a), self._time(b), (t1-t0)/1000, t1/1000)
                    if "采样估计" in detail:
                        result = "采样估计"
                writer.writerow(("", label, *timing, result, detail, "机械臂明细", *fields, number, name, *self.accels))
            motion.clear()
            stream.flush()
            if kind == "总计":
                return

    def _write(self):
        # 文件繁忙或磁盘写满时保留原表，在界面提示，不改变机械臂的执行结果。
        try:
            with _writer_lock:
                self.folder.mkdir(parents=True, exist_ok=True)
                stream = NamedTemporaryFile(mode="w", prefix=".抓球_", suffix=".tmp", dir=self.folder,
                                            encoding="utf-8-sig", newline="", delete=False)
                temp = Path(stream.name)
                try:
                    with stream:
                        self._rows(stream)
                    temp.replace(_destination(self.folder))
                finally:
                    temp.unlink(missing_ok=True)
        except (OSError, ValueError, csv.Error) as exc:
            self.on_error(f"本次日志未保存。{exc}")
