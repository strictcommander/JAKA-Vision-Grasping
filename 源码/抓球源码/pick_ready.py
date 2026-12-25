"""待机只建立连接、登记断网保护和核对反馈。动作接口由点击后的任务接管。"""

from contextlib import contextmanager, ExitStack
from threading import Event, Lock
from time import monotonic, perf_counter

from arm_motion import Arm
from grip_motion import HandStandby
from pick_task import at_home


class Preparation:
    def __init__(self, connection):
        self.connection = connection
        self.cancel = Event()
        self._lock = Lock()
        self._times = {}
        self.arm_job = self.hand_job = self.hand = None
        self.probe = None
        self.used = False
        self.arm_phase = "连接机械臂"

    @contextmanager
    def timed(self, name):
        # 同名准备只保留最近一轮的耗时，不创建或轮换日志表。
        start = perf_counter()
        result = "完成"
        note = []
        try:
            yield note
        except Exception as exc:
            result = "未通过"
            note.append(str(exc))
            raise
        finally:
            end = perf_counter()
            with self._lock:
                self._times[name] = (name, start, end, result, "  ".join(note))

    def rows(self):
        with self._lock:
            return sorted(self._times.values(), key=lambda row: row[1])

    def _arm(self, home):
        with ExitStack() as connections:
            with self.timed("连接并核对机械臂"):
                arm = connections.enter_context(Arm(home, self.cancel, connection=self.connection))
            self.arm_phase = "核实断网停止保护"
            with self.timed("断网停止保护") as note:
                configured = arm.prepare_standby()
                note.append("已设置并复核" if configured else "同一连接已设置，已复核")
                here = at_home(arm.origin(), home)
                note.append("位于初始位置" if here else "不在初始位置")
                return here

    def _hand(self):
        if self.cancel.is_set():
            return
        with self.timed("预连接灵巧手"):
            self.hand.prepare()

    def start(self, home, profile, arm_pool, hand_pool):
        if self.cancel.is_set():
            raise RuntimeError("本次准备已取消。")
        self.arm_phase = "连接机械臂"
        self.probe = None
        self.next_poll = monotonic() + 2.
        self.arm_job = arm_pool.submit(self._arm, home)
        if self.hand is None or self.used:
            self.used = False
            self.hand = HandStandby(profile)
            self.hand_job = hand_pool.submit(self._hand)

    def _check_idle(self, home):
        # 只复用已有连接读取实际位姿。没有保护时不在轮询中写设置或重连。
        if not self.connection.prepared():
            raise RuntimeError("原机械臂连接已失效。")
        with Arm(home, self.cancel, connection=self.connection) as arm:
            return at_home(arm.origin(), home)

    def poll(self, home, pool):
        # 预检、采样和动作使用同一队列。窗口线程不等待反馈，不积压轮询请求。
        if self.arm_job is None or not self.arm_job.done() or self.cancel.is_set():
            return
        if self.probe is not None and self.probe.done():
            self.arm_job, self.probe = self.probe, None
        if (self.probe is None and not self.arm_job.exception() and self.connection.prepared()
                and monotonic() >= self.next_poll):
            self.next_poll = monotonic() + 2.
            self.probe = pool.submit(self._check_idle, home)

    def status(self):
        """只读后台结果，窗口线程不调用设备。返回机械臂可用、可抓取、进度、故障说明。"""
        if self.cancel.is_set() or self.arm_job is None:
            return False, False, "等待准备", ""
        arm_done, hand_done = self.arm_job.done(), self.hand_job.done()
        arm_error = self.arm_job.exception() if arm_done else None
        hand_error = self.hand_job.exception() if hand_done else None
        if arm_error:
            return False, False, "机械臂准备失败，点重新读取", str(arm_error)
        if arm_done and not self.connection.prepared():
            return False, False, "机械臂连接失效，点重新读取", "机械臂连接或断网保护失效。"
        if self.used:
            return arm_done, False, "任务已中止，点重新读取", "上次任务已结束，需重新连接灵巧手。"
        if hand_error or self.hand.error:
            return arm_done, False, "灵巧手准备失败，点重新读取", str(hand_error or self.hand.error)
        if not arm_done:
            return False, False, self.arm_phase + ("  ·  灵巧手已连接" if hand_done else "  ·  连接灵巧手"), ""
        if not self.arm_job.result():
            return True, False, "机械臂未在初始位，请先回位", ""
        if not hand_done or not self.hand.ready():
            return True, False, "等待灵巧手反馈", ""
        return True, True, "设备已就绪  ·  等待球位稳定", ""

    def take(self, *args, **kwargs):
        if self.cancel.is_set() or self.used or not self.hand.ready():
            raise RuntimeError("灵巧手预连接已失效，请重新读取。")
        hand = self.hand.take(*args, **kwargs)
        self.used = True
        return hand

    def close(self):
        # 关闭时等准备线程交回所有权。机械臂连接由窗口统一释放，切换标定前必须释放手。
        self.cancel.set()
        for job in (self.arm_job, self.hand_job, self.probe):
            if job is not None:
                job.exception()
        if self.hand is not None:
            self.hand.close()
