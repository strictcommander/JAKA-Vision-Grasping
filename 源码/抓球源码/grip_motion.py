"""三指独立限力收紧。未确认三指全部受阻时保留末次指令，由主程序核实回位后再松手。"""

from dataclasses import dataclass, field
from math import isfinite
import multiprocessing as mp
from queue import Empty, Queue
from threading import Event, Lock, Thread
from time import monotonic, perf_counter, sleep

from grip_history import load_grips
from hand import (CHECK_INTERVAL, DRIVE_MAX, FINGERS, Hand, LINK_TIMEOUT, MAX_ANGLE, MAX_LEAD,
                  MAX_NO_PROGRESS, SETTLE_TIME, STEP_DEG, STEP_TIME,
                  ZERO_DEG, ZERO_TOL, at_zero)
from heights import BALLS, CONTROLLER, load_heights


# 原手控模块的两个只读超时都使用 RuntimeError。只承认明确的无应答错误，
# 不自动重试发送、设备身份不明、硬件保护或驱动器故障。
READ_TIMEOUTS = (
    "灵巧手 150 ms 内未有效应答，请检查手的电源、CAN 线和 USB。",
    "150 ms 内未收到完整的三指状态，已停止发送指令。",
)
RECOVERY_TIME = 8.0  # 包含重建会话和确认三指停稳的时间。
OPEN_WAIT = 5.0  # 抓取前张开和回位放球的到位时限。
CONTACT_WAIT = 1.5  # 末次收紧指令之后只累计有效反馈时间，提前确认就直接返回。
# 这台 021S 在空手停稳并重建连接后，下面三个绝对指令对应实测 18°、7°、13°。
# 张开目标和编码器读数不同。已经张得更开的手指无需反向收紧。
OPEN_COMMAND = (18.5, 9., 12.)
MIN_CLOSE_SPEED, MAX_CLOSE_SPEED = .5, 50.
REQUIRED_CONTACTS = len(FINGERS)
RELEASED_FINGERS = 2
# 只改变收紧时的 0x66 驱动力矩指令，不改原标定、逐指停发电流或硬件保护。
CLOSING_DRIVE = {"baseball": 230, "tennis": 230, "pingpong": 205}
# 抓球时下一条目标可领先实测角的上限已包含本步。标定记录仍按原规则校验。
MIN_CLOSE_LEAD, MAX_CLOSE_LEAD = 4.5, 10.
CLOSE_MAX_LEAD = 7.0
_KEEP_LEAD = object()  # 换球时省略参数才沿用当前值，显式传入 None 须报错。
# 角度上报分辨率为 1°。至少跨过两个整度的指令增量，按所选速度同步计时。
CONTACT_TRAVEL = 2.
LOCK_TOL_DEG = 1.  # 相对首次受阻角度容许一个编码器读数的波动。
# 021S 选配指尖法向力的量程为 20 N，精度为满量程的 2%，分辨率为 0.1 N。
# 空载和接触各有 0.4 N 误差。两次测量的误差范围必须分离。
PRESSURE_RANGE_N = 20.
PRESSURE_ERROR_N = PRESSURE_RANGE_N * .02


def _contact(baseline, pressure):
    return (0 <= round(baseline, 1) <= PRESSURE_ERROR_N and 0 < pressure < PRESSURE_RANGE_N
            and round(pressure - baseline, 1) > 2 * PRESSURE_ERROR_N)


def _open_enough(index, angle):
    return 0 <= angle <= ZERO_DEG[index] + ZERO_TOL


def _link_loss(exc):
    return isinstance(exc, (TimeoutError, ConnectionError)) or str(exc) in READ_TIMEOUTS


def _interval(speed):
    if (type(speed) not in (int, float) or not isfinite(speed)
            or not MIN_CLOSE_SPEED <= speed <= MAX_CLOSE_SPEED):
        raise ValueError(f"三指收紧速度应在 {MIN_CLOSE_SPEED:g} 至 {MAX_CLOSE_SPEED:g} °/s 之间。")
    return STEP_DEG / speed


def check_close_max_lead(value):
    # 限值必须能由整度反馈和半度指令精确达到，才能按同一边界复核受阻。
    if (type(value) not in (int, float) or not MIN_CLOSE_LEAD <= value <= MAX_CLOSE_LEAD
            or value % STEP_DEG != 0):
        raise ValueError(f"手指跟随偏差须在 {MIN_CLOSE_LEAD:g}° 至 {MAX_CLOSE_LEAD:g}° 之间，步长 {STEP_DEG:g}°。")
    return float(value)


@dataclass(frozen=True)
class Profile:
    ball: str
    current_tool_id: int
    current_user_id: int
    z_mm: float
    start_deg: tuple
    target_deg: tuple
    angles_deg: tuple
    drive_by_finger: tuple
    drive_setting: int

    def check_next(self, profile):
        if (not isinstance(profile, Profile) or profile.ball not in BALLS
                or profile.current_tool_id != self.current_tool_id
                or profile.current_user_id != self.current_user_id):
            raise ValueError("下一球的手指记录或工具坐标系不符。")


def load_profiles(results):
    """按球分别读最新高度和三指记录。标定更新不改变这两组参数。"""
    heights, grips = load_heights(results), load_grips(results)
    profiles = {}
    for ball, label in BALLS.items():
        h, g = heights.get(ball), grips.get(ball)
        if h is None or g is None:
            raise ValueError(f"缺少{label}的高度或三指记录。")
        if (h.get("controller_ip") != CONTROLLER[0]
                or h.get("pose_units") != ["mm"] * 3 + ["deg"] * 3):
            raise ValueError(f"{label}高度记录的控制器或位姿单位不符。")
        # 力度文件内的旧高度仅用于追溯。换工具或用户坐标系时仍须重新核对。
        if any(h[k] != g["height"][k] for k in ("current_tool_id", "current_user_id")):
            raise ValueError(f"{label}高度和三指记录的工具或用户坐标系不一致。")
        for i, (zero, start, target, actual, drive) in enumerate(zip(
                ZERO_DEG, g["start_deg"], g["target_deg"], g["angles_deg"], g["drive_by_finger"]), 1):
            steps = (target - start) / STEP_DEG
            if (abs(start-zero) > ZERO_TOL or target < OPEN_COMMAND[i-1] + STEP_DEG
                    or steps < 1 or not steps.is_integer()
                    or drive != min(DRIVE_MAX[ball], 199 + int(steps))
                    or not start < actual <= target + ZERO_TOL
                    or target - actual > MAX_LEAD + STEP_DEG):
                raise ValueError(f"{label}第 {i} 指的零位、角度或力矩与加载记录不符。")
        profiles[ball] = Profile(
            ball, h["current_tool_id"], h["current_user_id"], h["z_mm"], tuple(g["start_deg"]),
            tuple(g["target_deg"]), tuple(g["angles_deg"]), tuple(g["drive_by_finger"]),
            g["drive_setting"])
    return profiles


@dataclass
class _Sweep:
    targets: list
    homing: bool
    finished: list
    steps: int = 0
    current_stop: list = field(default_factory=lambda: [0, 0, 0])
    drive: list = field(default_factory=lambda: [200, 200, 200])
    pending: set = field(default_factory=set)
    tightened: set = field(default_factory=set)
    pressed: set = field(default_factory=set)
    locked: dict = field(default_factory=dict)
    start: tuple = field(init=False)
    stop_reason: list = field(default_factory=lambda: [""] * 3)

    def __post_init__(self):
        self.start = tuple(self.targets)


@dataclass
class _Travel:
    """记录一根手指的实际进展和连续静止段。失联、回弹不得刷新允许行程。"""

    high: float
    progress_at: float
    close_max_lead: float = field(default=CLOSE_MAX_LEAD, kw_only=True)
    moved: bool = False
    angle: float | None = None
    since: float = 0.
    target_at: float = 0.
    still_since: float | None = None

    def observe(self, actual, target, opened, now, interval, velocity=0):
        if actual > self.high:
            # 从被推开的姿态回正时也限制无进展行程，但回正不能当作受阻证据。
            if target > opened:
                self.moved = True
            self.high, self.progress_at = actual, target
        # 回正段不能累积受阻时间。
        if self.angle != actual or target <= opened:
            self.since, self.target_at = now, max(target, opened)
        if self.angle != actual:
            self.angle = actual
            self.still_since = None
        if velocity:
            self.still_since = None
        elif self.still_since is None:
            self.still_since = now
        return (self.moved and target - actual >= CONTACT_TRAVEL
                and target - self.target_at >= CONTACT_TRAVEL
                and now - self.since >= CONTACT_TRAVEL / STEP_DEG * interval)

    def limit_reason(self, target, actual):
        # 标定角度仅用于计算驱动力矩。实际行程按关节角、跟随偏差和反馈进展限制。
        if target > MAX_ANGLE:
            return "已到关节安全角度上限"
        if target - actual > self.close_max_lead:
            return "下一步超过跟随偏差上限"
        if target - self.progress_at > MAX_NO_PROGRESS:
            return "无进展行程已到上限"
        return ""

    def allowed(self, target, actual):
        return not self.limit_reason(target, actual)

    def settled(self, sent_at, now, interval):
        # 若电机仍在跟进，整度角度暂时不变也不能作为停稳依据。
        return (self.still_since is not None and sent_at is not None
                and now - max(sent_at, self.still_since) >= max(interval, SETTLE_TIME))

    def at_lead_limit(self, actual, target, sent_at, now, interval):
        if not (self.moved and actual == self.high and target - actual == self.close_max_lead
                and self.settled(sent_at, now, interval)):
            return False
        duration = CONTACT_TRAVEL / STEP_DEG * interval
        # 整度反馈下，连续三个半度指令已超过一个读数间隔。到跟随上限后
        # 保持末次指令再观察完整一步，观察总时间仍按原来的 2° 行程计算。
        return (target - self.target_at >= CONTACT_TRAVEL - STEP_DEG
                and now - self.since >= duration)


class _MissedGrip(RuntimeError):
    """收紧结束但未通过夹持判定。保留手势，等待主程序复核回程。"""

    def __init__(self, detail, reason="受阻不足三指"):
        super().__init__(detail)
        self.reason = reason


class _HandTrace:
    """每次动作只保留发令前、发令后首帧、末帧及各指首末指令，随原应答送回。"""

    def __init__(self, action):
        self.name = {"ready": "灵巧手连接", "prepare_open": "提前张开", "activate": "预连接复核",
                     "open": "张开", "grip": "收紧",
                     "check_hold": "持球复核", "release": "松手", "next_ball": "换球"}[action]
        self.before = self.after = self.latest = None
        self.first, self.last = {}, {}
        self.count = 0
        self.notes = []

    def note(self, title, detail):
        self.notes.append((perf_counter(),title,detail))

    def feedback(self, sample):
        self.latest = (perf_counter(), sample)
        if not self.count:
            self.before = self.latest
        elif self.after is None:
            self.after = self.latest

    def sent(self, at, finger, target, drive):
        # 只统计调用正常返回的指令。记录调用时刻，不代表此时已到位。
        record = (at, self.name + "发令", f"第 {finger} 指，目标 {target:g}°，驱动设定 {drive}")
        self.first.setdefault(finger, record)
        self.last[finger] = record
        self.count += 1

    def events(self, error=None, missed=False):
        rows = list(self.notes)
        if self.before is not None and (self.count or self.before is not self.latest):
            rows.append((self.before[0], self.name + "前反馈", self._detail(self.before[1])))
        rows.extend(self.first.values())
        rows.extend(row for i, row in self.last.items() if row is not self.first[i])
        if self.after is not None and self.after is not self.latest:
            rows.append((self.after[0], self.name + "发令后首帧", self._detail(self.after[1])))
        if self.latest is not None and (not self.count or self.latest is not self.before):
            suffix = "停稳" if self.name in ("提前张开", "张开", "松手") else "反馈"
            if error is not None or missed:
                suffix = "前反馈" if self.latest is self.before else "末次反馈"
            rows.append((self.latest[0], self.name + suffix, self._detail(self.latest[1])))
        detail = f"本阶段发送调用正常返回 {self.count} 次"
        if error is not None:
            rows.append((perf_counter(), self.name + "异常", f"{detail}，{error}"))
        elif self.count or missed:
            rows.append((perf_counter(), self.name + ("未确认抓稳" if missed else "完成"), detail))
        return sorted(rows, key=lambda row: row[0])

    @staticmethod
    def _detail(sample):
        return (f"角度 {sample['angles_deg']}°，电流 {sample['currents_ma']} mA，"
                f"速度反馈 {sample['velocity_raw']}")


class _Motion:
    """三指按顺序张开、收紧、放开。张开后允许被球推偏，收紧完成再验收。"""

    def __init__(self, hand, profile, guard, speed=2.0, on_pause=None, on_resume=None,
                 *, close_max_lead=CLOSE_MAX_LEAD):
        self.hand, self.profile, self.guard = hand, profile, guard
        self.state = "ready"
        self.open_angles = self.hold_angles = self.hold_targets = None
        self.hold_fingers = frozenset()
        self.open_pressure = None
        self.verify_at = 0
        self.interval = _interval(speed)
        self.close_max_lead = check_close_max_lead(close_max_lead)
        self.sent = [None] * 3
        self.limits, self.temps = tuple(hand.limits), tuple(hand.temps)
        self.on_pause, self.on_resume = on_pause, on_resume
        self.trial = self.previous = None
        self.recovered = self.pauses = 0
        self.trace = None

    @property
    def accepting_contact(self):
        # open 表示已完成空载张开，直到收紧验收通过才变为 grip。
        # 这一段只检查硬件保护和通信，不按空载角度、静止速度或空载电流判停。
        return self.state == "open"

    def _limit_fingers(self, sample):
        # 每指只锁存本轮第一次触线的读数。停发该指的后续指令，其他指独立加载。
        trial = self.trial
        if trial is None or trial.homing:
            return
        for i, (value, limit) in enumerate(zip(sample["currents_ma"], self.profile.drive_by_finger)):
            if abs(value) >= limit and not trial.current_stop[i]:
                trial.current_stop[i] = value
                trial.finished[i] = True
                if not trial.stop_reason[i] or i not in trial.locked:
                    trial.stop_reason[i] = f"达到单指停发电流 {value:g} mA"
            pressure = sample["normal_raw_n"][i]
            contact = _contact(self.open_pressure[i], pressure)
            # 单个压力跳值不作为接触，新会话复读确认前暂缓给该指下指令。
            if pressure >= PRESSURE_RANGE_N:
                trial.finished[i] = True
                trial.stop_reason[i] = "指尖压力达到量程"
            if contact and not trial.finished[i]:
                trial.pending.add(i)
            else:
                trial.pending.discard(i)
            if not contact:
                trial.pressed.discard(i)

    def _once(self, verify, fresh):
        verify = verify or monotonic() >= self.verify_at
        start = monotonic()
        sample = self.hand.fresh() if fresh else self.hand.read(verify=verify)
        # fresh 会重建反馈会话；Hand.connect 在启用上报前重新核对 021S、ID 及固件。
        if self.limits != tuple(self.hand.limits) or self.temps != tuple(self.hand.temps):
            raise RuntimeError("重连后保护参数发生变化，未继续动作。")
        if verify or fresh:
            self.verify_at = monotonic() + CHECK_INTERVAL
        for key in ("angles_deg", "currents_ma", "velocity_raw", "normal_raw_n", "temperature_c"):
            if len(sample[key]) != 3 or not all(map(isfinite, sample[key])):
                raise RuntimeError("三指反馈不完整或异常。")
        if any(not 0 <= a <= MAX_ANGLE for a in sample["angles_deg"]):
            raise RuntimeError("三指角度越界。")
        if any(abs(v) >= limit for v, limit in zip(sample["currents_ma"], self.limits)):
            raise RuntimeError("三指电流达到保护上限。")
        if any(not 0 < t < limit for t, limit in zip(sample["temperature_c"], self.temps)):
            raise RuntimeError("三指温度异常或达到保护上限。")
        if not fresh and monotonic()-start > CHECK_INTERVAL:
            raise TimeoutError("三指读数超时。")
        # 提前张手后仍在初始位，不能把意外位移当成已出发后的正常碰球。
        if self.state == "prepared_open" and (not self._opened(sample)
                                              or not self.same_pose(sample["angles_deg"], self.open_angles)):
            raise RuntimeError(f"提前张开后三指未保持张开停稳，实测 {sample['angles_deg']}°，请重新读取。")
        # 包括重连复核期间的每个有效样本。
        self._limit_fingers(sample)
        # 回程不看速度。只有至少两根原先收紧的手指明显退回张开区才判为松脱。
        # 发出首条放球指令后，张开属于正常动作。
        if self.state == "grip" and (self.trial is None or not self.trial.steps):
            reopened = [i for i in self.hold_fingers
                        if self.hold_angles[i] - sample["angles_deg"][i] > LOCK_TOL_DEG
                        and not self._closed(i, sample["angles_deg"][i])]
            if len(reopened) >= RELEASED_FINGERS:
                raise RuntimeError(f"持球时至少两指退回张开位置，可能松脱。实测 {sample['angles_deg']}°。")
        return sample

    def _pause(self, message):
        self.pauses += 1
        if self.pauses > 1:
            return
        self.deadline = monotonic() + RECOVERY_TIME
        if self.on_pause is not None:
            self.on_pause(message)
        elif self.state != "ready" and self.trial is None:
            raise RuntimeError("灵巧手通信中断，未接入机械臂暂停控制，已停止任务。")

    def _resume(self):
        self.guard()
        self.pauses -= 1
        if self.pauses > 0:
            return
        if self.on_resume is not None:
            self.on_resume()
        self.guard()

    def _recover(self, initial_deadline=None):
        if initial_deadline is None:
            self._pause("灵巧手读取超时，暂停动作并重建反馈。")
        else:
            # 首次连接已在工作进程内暂停并重建，沿用同一时限和新会话。
            self.pauses, self.deadline = 1, initial_deadline
        end = self.deadline
        stable = anchor = None
        fresh = initial_deadline is None
        while monotonic() < end:
            self.guard()
            try:
                if fresh:
                    # 未恢复应答前只查询固件。避免掉线时无效地反复开关适配器。
                    self.hand.confirm_link()
                    self.guard()
                verify = stable is not None and monotonic() - stable >= SETTLE_TIME
                sample = self._once(verify, fresh)
            except (OSError, RuntimeError) as exc:
                if not _link_loss(exc):
                    raise
                fresh = True
                stable = None
                sleep(.04)
                continue
            self.guard()
            fresh = False
            angles = sample["angles_deg"]
            contact = self.accepting_contact
            opening = (self.trial is not None and self.trial.homing
                       and (self.state == "ready" or self.trial.steps > 0))
            carrying = self.state == "grip" and not opening
            if not (contact or carrying):
                # 张开、放球时允许向伸直方向偏转，真实行程由 _once 检查。
                if self.previous:
                    for i, (a,b) in enumerate(zip(angles,self.previous)):
                        if (a-b if opening else abs(a-b)) > ZERO_TOL:
                            raise RuntimeError(f"断链时第 {i+1} 指角度异常变化，未恢复任务。")
                if self.state == "release" and not self._opened(sample):
                    raise RuntimeError("重连后三指未保持原姿态，已停止任务。")
            if not (contact or carrying) and any(sample["velocity_raw"]):
                stable = None
            elif stable is None or (not (contact or carrying) and anchor != angles):
                stable, anchor = monotonic(), list(angles)
            elif monotonic() < end and verify:
                if self.trial is not None:
                    # 失联前的压力不能作为恢复后再加力的依据。
                    for i in self.trial.pending:
                        self.trial.finished[i] = True
                        self.trial.stop_reason[i] = "通信恢复后不再补收"
                    self.trial.pending.clear()
                    self.trial.pressed.clear()
                    self.trial.locked.clear()
                self._resume()
                self.recovered += 1
                return sample
            sleep(.02)
        raise RuntimeError(f"{RECOVERY_TIME:g} 秒内未恢复可靠的三指反馈，已停止，不补发动作。")

    def read(self, verify=False, fresh=False):
        self.guard()
        try:
            sample = self._once(verify, fresh)
        except (OSError, RuntimeError) as exc:
            if not _link_loss(exc):
                raise
            sample = self._recover()
        self.guard()
        self.previous = tuple(sample["angles_deg"])
        if self.trace is not None:
            self.trace.feedback(sample)
        return sample

    @staticmethod
    def same_pose(angles,reference):
        return all(abs(a-b) <= ZERO_TOL for a,b in zip(angles,reference))

    @staticmethod
    def _opened(sample):
        return (all(_open_enough(i, a) for i,a in enumerate(sample["angles_deg"]))
                and not any(sample["velocity_raw"])
                and all(abs(v) <= 10 for v in sample["currents_ma"]))

    def _closed(self, i, angle):
        return angle > max(ZERO_DEG[i] + ZERO_TOL, self.open_angles[i])

    def monitor(self, verify=False):
        sample = self.read(verify=verify)
        if self.state == "release" and not self._opened(sample):
            raise RuntimeError(f"放球后三指未保持张开，实测 {sample['angles_deg']}°。")
        return sample

    def _open_baseline(self, sample):
        self.open_angles = tuple(sample["angles_deg"])
        self.open_pressure = tuple(sample["normal_raw_n"])

    def prepare_open(self):
        # 仅接受用户主动发起的检查。重复检查只核对已验收的状态。
        if self.state == "prepared_open":
            return self.monitor(verify=True)
        sample = self.execute("open")
        self.state = "prepared_open"
        return sample

    def next_ball(self, profile, *, close_max_lead=_KEEP_LEAD):
        # 允许在初始位跳过已移出的目标。张开或松手已验收，只读复核，不发令或重复等待。
        if self.state not in ("open", "release") or self.trial is not None:
            raise RuntimeError("尚未完成张开或松手，不能切换球种。")
        self.profile.check_next(profile)
        lead = self.close_max_lead if close_max_lead is _KEEP_LEAD else check_close_max_lead(close_max_lead)
        sample = self.read(verify=True)
        if not self._opened(sample):
            raise RuntimeError(f"换球前未保持张开停稳，实测 {sample['angles_deg']}°。")
        self.profile, self.close_max_lead = profile, lead
        self._open_baseline(sample)
        self.hold_angles = self.hold_targets = None
        self.hold_fingers = frozenset()
        self.sent = [None] * 3
        self.state = "open"
        return sample

    def _next_close_target(self, trial, travel, sample, i):
        # 发令和末端复核共用同一套行程、电流和停发条件。
        if trial.finished[i] or i in trial.pending:
            return None
        current = trial.targets[i]
        target = round(current + STEP_DEG, 1)
        actual = sample["angles_deg"][i]
        # 回正与收紧都要核对实时跟随。被动回弹超过下一目标时不发反向指令。
        reason = travel[i].limit_reason(target, actual)
        if actual > target and (current < OPEN_COMMAND[i] or not _open_enough(i, actual)):
            reason = "反馈已越过下一目标，不反向发令"
        trial.stop_reason[i] = reason
        return None if reason else target

    def advance(self, trial, sample, travel):
        # 每次按上条指令递进半度。单指受阻时只停这一指，其余指独立推进。
        latest = monotonic() + LINK_TIMEOUT
        for i, current in enumerate(trial.targets):
            opened = OPEN_COMMAND[i]
            target = self._next_close_target(trial, travel, sample, i)
            if target is None:
                continue
            if current < opened:
                drive = 200
            else:
                # 由 200 逐步升至本球上限；越过标定角度后不再加力。
                p = self.profile
                first = opened + STEP_DEG
                span = p.target_deg[i] - first
                cap = CLOSING_DRIVE[p.ball]
                # 被向内推偏的角度不算已主动加载，不能按偏转量突然增大驱动。
                delta = target - max(opened, trial.start[i]) - STEP_DEG
                drive = cap if delta >= span else 200 + int(delta*(cap-200)/span)
            self._send(trial, i, target, drive, latest)

    def _send(self, trial, i, target, drive, latest):
        if not trial.homing and self.sent[i] is not None:
            wait = self.sent[i] + self.interval - monotonic()
            if wait > 0:
                sleep(wait)
        self.guard()
        if monotonic() > latest:
            raise RuntimeError("灵巧手反馈超时，未继续发送。")
        self.sent[i] = monotonic()
        if self.trace is not None:
            sent_at = perf_counter()
        try:
            self.hand.send(FINGERS[i], target, drive)
        except Exception as exc:
            raise RuntimeError(f"第 {i+1} 指指令是否到达未知，已停止，不重发。{exc}") from exc
        trial.targets[i], trial.drive[i] = target, drive
        trial.steps += 1
        if self.trace is not None:
            self.trace.sent(sent_at, FINGERS[i], target, drive)

    def _tighten(self, trial, sample, checked, candidates, travel):
        # 仅新会话也确认压力时，按原力矩追加一次半度。触线、失联、反向均不补收。
        latest = monotonic() + LINK_TIMEOUT
        for i in sorted(candidates):
            # 两次读取互相矛盾时，不再对这一指加力，也不能把它当成压感接触。
            trial.finished[i] = True
            if not trial.stop_reason[i]:
                trial.stop_reason[i] = "压力未通过补收条件"
            if i not in trial.pending:
                continue
            trial.pending.remove(i)
            target = round(trial.targets[i] + STEP_DEG, 1)
            angle = checked["angles_deg"][i]
            if (self.sent[i] is None or sample["velocity_raw"][i] or checked["velocity_raw"][i]
                    or abs(angle - sample["angles_deg"][i]) > ZERO_TOL
                    or trial.targets[i] < OPEN_COMMAND[i] or target <= max(angle, sample["angles_deg"][i])
                    or not travel[i].allowed(target, angle)):
                continue
            self._send(trial, i, target, trial.drive[i], latest)
            trial.tightened.add(i)
            trial.pressed.add(i)
            trial.stop_reason[i] = "压力确认后补收半度"

    def _closing_contacts(self, trial, travel, sample):
        now = monotonic()
        at_limit = set()
        for i, angle in enumerate(sample["angles_deg"]):
            if i in trial.locked:
                # 只和首次受阻读数比较，不能逐帧移动基准。锁定后不要求再走 2°。
                if (abs(angle - trial.locked[i]) > LOCK_TOL_DEG or not self._closed(i, angle)
                        or (i in trial.tightened and i not in trial.pressed)):
                    del trial.locked[i]
                    trial.stop_reason[i] += "，后续反馈未保持受阻"
                    trial.pressed.discard(i)
                    travel[i].angle = None
                continue
            target = trial.targets[i]
            # 被动向内偏转时，发令前继续变化的角度也不能算作主动收紧的进展。
            baseline = max(OPEN_COMMAND[i], trial.start[i])
            blocked = travel[i].observe(angle, target, baseline, now, self.interval,
                                        sample["velocity_raw"][i])
            if self.sent[i] is None or target <= OPEN_COMMAND[i] or not self._closed(i, angle):
                continue
            if blocked or i in trial.pressed:
                # 先受阻的手指保持末次目标，其余手指独立收紧。
                trial.finished[i] = True
                trial.pending.discard(i)
                if not trial.stop_reason[i]:
                    trial.stop_reason[i] = "持续受阻，保持指令"
                trial.locked[i] = angle
            elif (not trial.finished[i] and i not in trial.pending
                  and travel[i].at_lead_limit(angle, target, self.sent[i], now, self.interval)):
                # 触及跟随上限本身不算受阻，本指还需有主动进展并持续静止，随后换会话复核。
                at_limit.add(i)
        return frozenset(trial.locked) | at_limit

    def _hold(self, sample, fingers):
        # grip 表示保持末次目标，不代表一定夹住了球。此后直到收到放球指令都只读取反馈。
        self.hold_fingers = frozenset(fingers)
        self.hold_angles = tuple(sample["angles_deg"])
        self.hold_targets = tuple(self.trial.targets)
        self.state, self.trial = "grip", None

    def retain_on_miss(self):
        if self.state != "missed" or self.trial is None or self.trial.homing:
            raise RuntimeError("当前阶段不能按未抓稳处理。")
        # 只以新会话中实测收拢的指头监测回程意外张开，不把它们标成受阻或追加力度。
        sample = self.read(fresh=True)
        self._hold(sample, (i for i, a in enumerate(sample["angles_deg"]) if self._closed(i, a)))

    def _record_stops(self, trial, sample, fingers, outcome):
        if self.trace is None:
            return
        for i, finger in enumerate(FINGERS):
            why = trial.stop_reason[i]
            if i in fingers and i not in trial.locked:
                why = "跟随上限处受阻已复核"
            if not why:
                why = "等待压力复核" if i in trial.pending else outcome
            sent = self.sent[i]
            last = "未发令" if sent is None else f"末令 {trial.targets[i]:g}°"
            self.trace.note("逐指停发原因", f"第 {finger} 指，{why}，{last}，"
                            f"实测 {sample['angles_deg'][i]:g}°，速度反馈 {sample['velocity_raw'][i]}，"
                            f"电流 {sample['currents_ma'][i]:g} mA，{'计入' if i in fingers else '未计入'}受阻")

    def _confirmed(self, trial, sample, fingers):
        if fingers != frozenset(range(REQUIRED_CONTACTS)):
            raise RuntimeError("收紧复核结果缺少手指，未确认抓稳。")
        self._record_stops(trial, sample, fingers, "三指受阻均已复核")
        self._hold(sample, fingers)
        sample["stable_fingers"] = tuple(FINGERS[i] for i in sorted(fingers))
        sample["tightened"] = tuple(FINGERS[i] for i in sorted(trial.tightened))
        sample["current_stop"] = tuple(trial.current_stop) if any(trial.current_stop) else None
        sample["angle_mismatch"] = not self.same_pose(self.hold_angles,self.profile.angles_deg)
        return sample

    def _same_final_pose(self, trial, checked):
        # 到时后的复读只能确认先前已经锁定的三指，不能借用复读时间新增受阻证据。
        if len(trial.locked) != REQUIRED_CONTACTS or trial.pending or any(checked["velocity_raw"]):
            return False
        return all(self._closed(i, angle) and abs(angle - trial.locked[i]) <= LOCK_TOL_DEG
                   and (i not in trial.tightened or i in trial.pressed)
                   for i, angle in enumerate(checked["angles_deg"]))

    def _grip(self, initial):
        # 三指依次发令，另给反馈和调度留出时间。50°/s 时同一指每半度至少间隔 10 ms。
        self.hand.send_gap = min(Hand.send_gap, self.interval / (len(FINGERS) + 2))
        # 下降后逐指取起点。只有仍在空手零位误差带内才用标定的绝对张开指令。
        # 保留原空手基准用于区分被动偏转，张开阶段的发令也不能计入本次收紧。
        self.sent = [None] * 3
        origin = [command if abs(a-z) <= ZERO_TOL else a
                  for a,z,command in zip(initial["angles_deg"], ZERO_DEG, OPEN_COMMAND)]
        trial = self.trial = _Sweep(origin, False, [False]*3)
        travel = [_Travel(a, z, close_max_lead=self.close_max_lead)
                  for a, z in zip(initial["angles_deg"], origin)]
        self._limit_fingers(initial)
        self._closing_contacts(trial, travel, initial)
        last = monotonic()
        due = last + self.interval
        deadline = last + CONTACT_WAIT
        incomplete_check = False
        while True:
            # 收紧加速时，最后一次轮询只睡到下一步到期，不追发延误的指令。
            sleep(.015 if self.interval >= STEP_TIME else min(.015, max(0., due - monotonic())))
            start = monotonic()
            step = start >= due
            epoch = self.recovered
            sample = self.read(verify=step)
            now = monotonic()
            if epoch == self.recovered and now-last > CHECK_INTERVAL:
                raise RuntimeError("灵巧手状态更新中断。")
            last = now
            if epoch == self.recovered:
                if now > deadline:
                    break
                held = self._closing_contacts(trial, travel, sample)
                if len(held) == REQUIRED_CONTACTS or (step and trial.pending):
                    # 新会话复核三指各自的受阻状态，或单独核实指尖压力。
                    pending = trial.pending.copy()
                    ready = len(trial.locked) == REQUIRED_CONTACTS and not pending
                    checking_at = monotonic()
                    checked = self.read(fresh=True)
                    last = monotonic()
                    if self.trace is not None:
                        self.trace.note("收紧复核", f"复读 {(last-checking_at)*1000:.1f} ms，"
                            f"起读时剩余 {(deadline-checking_at)*1000:.1f} ms，"
                            f"锁定指号 {[i+1 for i in sorted(trial.locked)]}，"
                            f"复读前速度 {sample['velocity_raw']}，复读后速度 {checked['velocity_raw']}")
                    if epoch == self.recovered:
                        if last > deadline:
                            # 只允许完成时限内已启动的一次只读复核，绝不补发指令。
                            if (ready and checking_at <= deadline and last-checking_at <= CONTACT_WAIT
                                    and self._same_final_pose(trial, checked)):
                                return self._confirmed(trial, checked, frozenset(trial.locked))
                            sample = checked
                            incomplete_check = True
                            break
                        confirmed = self._closing_contacts(trial, travel, checked)
                        fingers = held.intersection(confirmed)
                        if len(fingers) == REQUIRED_CONTACTS:
                            return self._confirmed(trial, checked, fingers)
                        if step and pending:
                            before = trial.steps
                            self._tighten(trial, sample, checked, pending, travel)
                            if trial.steps > before:
                                sent = monotonic()
                                deadline = sent + CONTACT_WAIT
                                due = sent + self.interval
                        # 单纯复核不推迟另一根手指的下一步，也不重置判断时限。
                        last = monotonic()
                        continue
            if epoch != self.recovered:
                # 清空停滞计时和压感依据。重连不能重置行程、重发或累计断联时间。
                for finger in travel:
                    finger.angle = None
                last = monotonic()
                deadline += last - start
                due = last + self.interval
                continue
            if step:
                before = trial.steps
                self.advance(trial, sample, travel)
                due = now + self.interval
                if trial.steps > before:
                    deadline = monotonic() + CONTACT_WAIT
        locked = "、".join(str(FINGERS[i]) for i in sorted(trial.locked)) or "无"
        self.state = "missed"
        self._record_stops(trial, sample, () if incomplete_check else trial.locked, "收紧判定到时")
        if incomplete_check:
            raise _MissedGrip(f"{BALLS[self.profile.ball]}收紧复核未通过，未确认抓稳。锁定指号 {locked}，"
                              f"实测 {sample['angles_deg']}°。", "收紧复核未通过")
        # 保留末次读数之前的线索，便于区分跟随滞后、运动未停和提前限流。
        added = [max(0., target - finger.target_at) for target, finger in zip(trial.targets, travel)]
        detail = f" 角度最后变化后追加 {added}°，速度反馈 {sample['velocity_raw']}。"
        if any(trial.current_stop):
            detail += f" 触发限流时 {trial.current_stop} mA。"
        raise _MissedGrip(f"{BALLS[self.profile.ball]}受阻不足三指，未确认抓稳。锁定指号 {locked}，末次目标 {trial.targets}°，实测 {sample['angles_deg']}°，"
                          f"电流 {sample['currents_ma']} mA。{detail}")

    def execute(self, action):
        if action == "check_hold" and self.state == "grip":
            return self.monitor(verify=True)
        if action == "open" and self.state == "prepared_open":
            # 待机中已经完成张开、停稳和新会话验收，本次只读复核并重取空载基线。
            sample = self.monitor(verify=True)
            self._open_baseline(sample)
            self.state = "open"
            return sample
        if (self.state, action) not in (("ready", "open"), ("open", "grip"), ("grip", "release")):
            raise RuntimeError("当前阶段不能执行这项三指动作。")
        sample = self.monitor(verify=True)
        if action == "grip":
            return self._grip(sample)
        if action == "open" and any(sample["velocity_raw"]):
            raise RuntimeError("三指尚未停稳。")
        if action == "release":
            origin = self.hold_targets
        else:
            origin = tuple(max(z,a) for z,a in zip(OPEN_COMMAND,sample["angles_deg"]))
        # 空行程就停下的手指可能已比张开指令更开，松手时不能反向收紧。
        done = [(action == "open" and _open_enough(i, a))
                or (action == "release" and origin[i] <= OPEN_COMMAND[i])
                for i,a in enumerate(sample["angles_deg"])]
        trial = self.trial = _Sweep(list(origin), True, done)
        # 抓取前和回位放球都只发一次张开目标。发令前复核，之后只读，不补发。
        self.hand.send_gap = Hand.send_gap
        if not all(done):
            checked = self.read(verify=True)
            latest = monotonic() + LINK_TIMEOUT
            for i, angle in enumerate(checked["angles_deg"]):
                if done[i] or angle < ZERO_DEG[i]-ZERO_TOL:
                    continue
                if action == "open" and _open_enough(i, angle):
                    continue
                self._send(trial, i, OPEN_COMMAND[i], 200, latest)
        end = monotonic()
        stable = anchor = None
        last = monotonic()
        while True:
            sleep(0.015)
            read_start = monotonic()
            epoch = self.recovered
            sample = self.read()
            now = monotonic()
            if epoch != self.recovered:
                stable = None
                # 断联期间暂停计时，保留之前已用的等待时间，停稳须重新确认。
                end += now - read_start
            elif now - last > CHECK_INTERVAL:
                raise RuntimeError("灵巧手状态更新中断。")
            last = now
            if now-end > OPEN_WAIT:
                raise RuntimeError(f"三指最终未到位或未停稳。张开未到位，"
                                   f"实测 {sample['angles_deg']}°，电流 {sample['currents_ma']} mA。")
            if not self._opened(sample):
                stable = None
                continue
            if stable is None or not self.same_pose(sample["angles_deg"], anchor):
                stable, anchor = now, tuple(sample["angles_deg"])
            if now-stable < SETTLE_TIME:
                continue
            final = self.read(fresh=True)
            last = monotonic()
            if epoch != self.recovered:
                stable = None
                end += last - now
                continue
            if not self._opened(final) or not self.same_pose(final["angles_deg"], anchor):
                stable = None
                continue
            if action == "open":
                self._open_baseline(final)
            self.state, self.trial = action, None
            return final


def _worker(profile, channel, stop, pulse, alive, factory, speed, ack, tracing=False, standby=False,
            close_max_lead=CLOSE_MAX_LEAD):
    # 厂商库会修改当前目录。一次手动抓取或一批自动抓取共用一个专用子进程。
    trace = _HandTrace("ready") if tracing else None

    def reply(kind, value):
        if not tracing:
            channel.send((kind, value))
            return
        if trace is None:
            rows = [(perf_counter(), "三指监测异常", value)]
        elif kind == "error":
            rows = trace.events(error=value)
        else:
            rows = trace.events(missed=value.get("missed"))
        channel.send((kind, value, rows))

    def guard():
        alive.value = monotonic()
        if stop.value or alive.value - pulse.value > 0.5:
            raise RuntimeError("三指已中止，保留最后目标。")

    def notify(kind, value=None):
        # 回调只在主进程执行。回调收到并确认前，子进程不允许发下一步。
        ack.value = False
        channel.send((kind, value))
        end = monotonic() + .5
        while not ack.value:
            guard()
            if monotonic() >= end:
                raise RuntimeError("机械臂未确认三指暂停或恢复信号，已停止。")
            sleep(.005)

    device = factory()
    try:
        initial_deadline = None
        while True:
            guard()
            if initial_deadline is not None and monotonic() >= initial_deadline:
                raise RuntimeError(f"{RECOVERY_TIME:g} 秒内未能建立灵巧手连接。")
            try:
                device.connect()
                break
            except (OSError, RuntimeError) as exc:
                if not _link_loss(exc):
                    raise
                if initial_deadline is None:
                    initial_deadline = monotonic() + RECOVERY_TIME
                    if ack is not None:
                        notify("pause", "等待灵巧手重新应答，未发送运动指令。")
                device.close()
                sleep(.04)
        motion = _Motion(device, profile, guard, speed,
                         (lambda reason: notify("pause", reason)) if ack is not None else None,
                         (lambda: notify("resume")) if ack is not None else None,
                         close_max_lead=close_max_lead)
        motion.trace = trace
        if initial_deadline is not None:
            motion._recover(initial_deadline)
        reply("ready", motion.monitor(verify=True))
        motion.trace = trace = None
        while not stop.value:
            if channel.poll(0.035):
                request = channel.recv()
                action = request[0] if isinstance(request, tuple) else request
                if tracing:
                    motion.trace = trace = _HandTrace(action)
                try:
                    if standby and action == "prepare_open":
                        result = motion.prepare_open()
                    elif standby:
                        # 预连接与接管本身都不张手，待机时唯一允许的动作是明确请求的提前张开。
                        if action != "activate" or motion.state not in ("ready", "prepared_open"):
                            raise RuntimeError("预连接尚未交给抓取任务，不能操作三指。")
                        first, speed, close_max_lead, callbacks = request[1]
                        profile.check_next(first)
                        motion.interval = _interval(speed)
                        motion.close_max_lead = check_close_max_lead(close_max_lead)
                        result = motion.monitor(verify=True)
                        motion.profile = first
                        if not callbacks:
                            motion.on_pause = motion.on_resume = None
                        standby = False
                    elif action == "next_ball":
                        next_profile, next_lead = request[1]
                        result = motion.next_ball(next_profile, close_max_lead=next_lead)
                    else:
                        result = motion.execute(action)
                except _MissedGrip as exc:
                    # 只接收正常收紧后的判定失败。硬件故障、失联和发令不明仍向外抛出。
                    if action != "grip":
                        raise
                    if trace is not None:
                        trace.note("收紧判定",str(exc))
                    motion.retain_on_miss()
                    result = dict(missed=True, reason=exc.reason, angles_deg=motion.hold_angles)
                reply(action, result)
                motion.trace = trace = None
            else:
                motion.monitor()
    except Exception as exc:
        if not stop.value:
            reply("error", str(exc))
    finally:
        # 任何异常、取消或退出都不自动开手，避免持球期间掉落。
        try:
            device.close()
        finally:
            channel.close()


class Gripper:
    """由后台任务串行调用。共享停止事件，机械臂移动时持续监测三指。"""

    def __init__(self, profile, cancel, *, speed=2.0, close_max_lead=CLOSE_MAX_LEAD,
                 factory=Hand, on_pause=None, on_resume=None):
        _interval(speed)
        self.close_max_lead = check_close_max_lead(close_max_lead)
        if (on_pause is None) != (on_resume is None):
            raise ValueError("须同时接入三指暂停和恢复信号。")
        self.on_pause, self.on_resume = on_pause, on_resume
        self.command = None
        self.service_prediction = None
        self.speed = speed
        self.profile, self.cancel, self.factory = profile, cancel, factory
        self.replies = Queue()
        self.error = None
        self._close_error = None
        self.trace = self.trace_error = None
        self._standby = self._activated = self._paused = False
        self._open_cancel = None

    def _cancelled(self):
        opening = self._open_cancel
        return self.cancel.is_set() or (opening is not None and opening.is_set())

    def _publish(self, rows):
        # 日志接收端只入队。记录失败不能改变控制结果、取消标志或设备报错。
        if self.trace is None:
            return
        try:
            for row in rows:
                self.trace(*row)
        except Exception as exc:
            self.trace_error = str(exc)

    def _watch(self):
        ready = paused = False
        fault_rows = ()
        deadline = monotonic() + 15
        try:
            while not self.stop.value:
                if self._cancelled():
                    raise RuntimeError("已请求停止，未继续操作三指。")
                self.pulse.value = monotonic()
                if self.channel.poll(0.015):
                    message = self.channel.recv()
                    kind, value = message[:2]
                    if kind == "error":
                        if len(message) == 3:
                            fault_rows = message[2]
                        raise RuntimeError(value)
                    if kind in ("pause", "resume"):
                        if self.ack is None or paused == (kind == "pause"):
                            raise RuntimeError("三指暂停状态不一致。")
                        paused = kind == "pause"
                        if paused:
                            self._paused = True
                        # 预连接恢复期间只更新就绪状态，不触发机械臂的暂停或恢复动作。
                        if not self._standby or self._activated:
                            if paused:
                                self.on_pause(value)
                            else:
                                self.on_resume()
                        if self._cancelled():
                            raise RuntimeError("已请求停止，不再恢复三指动作。")
                        self.ack.value = True
                        self._paused = paused
                        continue
                    ready = True
                    if kind == "activate":
                        self._activated = True
                    if len(message) == 3:
                        self._publish(message[2])
                    self.replies.put((kind, value))
                # 等待回调或动作期间允许厂商的会话重建。机械臂在运动时若
                # SDK 整体卡死，不能等到普通进程看门狗到期才请求机械臂停止。
                timeout = 2.0 if paused or self.command in ("prepare_open","open","grip","release") else .30
                if ((ready and monotonic() - self.alive.value > timeout)
                        or (not ready and monotonic() > deadline)):
                    raise RuntimeError("灵巧手进程无应答。")
        except Exception as exc:
            if not self.stop.value:
                self.error = str(exc) or "灵巧手连接中断。"
                self.stop.value = True
                self.cancel.set()
                self._publish(fault_rows)
                self.replies.put(("error", self.error))

    def _wait_reply(self, action):
        service = self.service_prediction
        if service is None or action not in ("grip", "release"):
            return self.replies.get()
        # 只在调用线程处理预检。先取已有应答，回调提前结束时用剩余时间等应答，避免空转。
        wait = 0.
        while True:
            try:
                return self.replies.get(timeout=wait)
            except Empty:
                pass
            if self._cancelled() or self.stop.value:
                raise RuntimeError(self.error or "已请求停止，未继续操作三指。")
            start = monotonic()
            if not self._paused:
                try:
                    service(.01)
                except BaseException:
                    self.stop.value = True
                    self.cancel.set()
                    raise
            wait = max(0., .01 - (monotonic() - start))

    def _call(self, action, data=None):
        if self._cancelled() or self.stop.value:
            raise RuntimeError(self.error or "已停止，未操作三指。")
        self.command = action
        try:
            if action != "ready":
                self.channel.send((action, data) if action in ("next_ball", "activate") else action)
            name, value = self._wait_reply(action)
        finally:
            self.command = None
        if name != action or self._cancelled() or self.stop.value:
            raise RuntimeError(self.error or "三指已停止或应答不匹配。")
        return value

    def __enter__(self):
        if not self._standby:
            return self._connect()
        if self._activated:
            raise RuntimeError("预连接已交给抓取任务，不能重复接管。")
        try:
            self._call("activate", (self.profile, self.speed, self.close_max_lead, self.on_pause is not None))
        except Exception:
            self.__exit__(None, None, None)
            raise
        return self

    def _connect(self):
        if self.cancel.is_set():
            raise RuntimeError("已停止，未连接灵巧手。")
        ctx = mp.get_context("spawn")
        self.stop = ctx.RawValue("b", False)
        self.pulse = ctx.RawValue("d", monotonic())
        self.alive = ctx.RawValue("d", monotonic())
        self.ack = ctx.RawValue("b", False) if self._standby or self.on_pause is not None else None
        self.channel, child = ctx.Pipe()
        self.process = ctx.Process(target=_worker, daemon=True,
                                   args=(self.profile, child, self.stop, self.pulse, self.alive,
                                         self.factory, self.speed, self.ack,
                                         self.trace is not None or self._standby, self._standby,
                                         self.close_max_lead))
        try:
            self.process.start()
        except Exception:
            self.channel.close()
            raise
        finally:
            child.close()
        self.watcher = Thread(target=self._watch, daemon=True)
        self.watcher.start()
        try:
            self._call("ready")
        except Exception:
            self.__exit__(None, None, None)
            raise
        return self

    def _disconnect(self):
        self.stop.value = True
        self.watcher.join()
        self.process.join(2)
        self.channel.close()
        if self.process.is_alive():
            self.process.terminate()
            self.process.join(1)
            self._close_error = "灵巧手进程未正常退出。"
        elif self.process.exitcode != 0:
            self._close_error = "灵巧手进程退出异常。"
        self.error = self.error or self._close_error

    def __exit__(self, kind, exc, traceback):
        self._disconnect()
        if self.error and (kind is None or isinstance(exc, InterruptedError)):
            raise RuntimeError(self.error)

    def open(self):
        return self._call("open")

    def grip(self):
        return self._call("grip")

    def check_hold(self):
        return self._call("check_hold")

    def release(self):
        return self._call("release")

    def next_ball(self, profile, *, close_max_lead=_KEEP_LEAD):
        """初始位张开或松手后，将下一球档案和跟随差一起交给子进程，复核通过才切换。"""
        lead = self.close_max_lead if close_max_lead is _KEEP_LEAD else check_close_max_lead(close_max_lead)
        sample = self._call("next_ball", (profile, lead))
        self.profile, self.close_max_lead = profile, lead
        return sample


class HandStandby:
    """自动待机只读保活。用户可明确要求提前张开，一次预连接只交给一个任务。"""

    def __init__(self, profile, *, factory=Hand):
        self._hand = Gripper(profile, Event(), factory=factory)
        self._hand._standby = True
        self._lock = Lock()
        self._closed = Event()
        self._prepared = self._opened = self._taken = False

    @property
    def error(self):
        return self._hand.error or ""

    def ready(self):
        # 界面轮询不等待设备、进程或准备线程。接管时由子进程另行同步复核。
        hand = self._hand
        return (self._prepared and not self._taken and not self._closed.is_set() and hand._open_cancel is None
                and not hand._paused and not hand.stop.value and not hand.cancel.is_set()
                and not hand.error and hand.watcher.is_alive()
                and monotonic() - hand.alive.value <= .30)

    def opened(self):
        return self._opened and self.ready()

    def prepare(self):
        with self._lock:
            if self._closed.is_set() or self._prepared:
                raise RuntimeError("灵巧手预连接已关闭或已建立。")
            try:
                self._hand._connect()
            except Exception as exc:
                self._hand.error = self._hand.error or str(exc)
                self._closed.set()
                raise
            self._prepared = True

    def prepare_open(self, cancel):
        """调用方已核对机械臂停在初始位。阻塞至三指张开验收完成，保留本次预连接。"""
        with self._lock:
            if not self.ready():
                raise RuntimeError(self.error or "灵巧手预连接尚未就绪或已交出。")
            if cancel.is_set():
                raise RuntimeError("已停止，未提前张开三指。")
            hand = self._hand
            hand._open_cancel = cancel
            try:
                if self._closed.is_set():
                    raise RuntimeError("预连接已关闭，未提前张开三指。")
                sample = hand._call("prepare_open")
                self._opened = True
                return sample
            except Exception as exc:
                hand.error = hand.error or str(exc) or "提前张开失败，请重新读取。"
                hand.cancel.set()
                raise
            finally:
                hand._open_cancel = None

    def take(self, profile, cancel, *, speed=2., close_max_lead=CLOSE_MAX_LEAD,
             on_pause=None, on_resume=None):
        _interval(speed)
        close_max_lead = check_close_max_lead(close_max_lead)
        if (on_pause is None) != (on_resume is None):
            raise ValueError("须同时接入三指暂停和恢复信号。")
        with self._lock:
            if not self.ready():
                raise RuntimeError(self.error or "灵巧手预连接尚未就绪或已交出。")
            if cancel.is_set():
                raise RuntimeError("已停止，未接管灵巧手。")
            hand = self._hand
            hand.profile.check_next(profile)
            self._taken = True
            hand.profile, hand.speed, hand.close_max_lead = profile, speed, close_max_lead
            hand.on_pause, hand.on_resume = on_pause, on_resume
            hand.cancel = cancel
            return hand

    def close(self):
        self._closed.set()
        if self._hand._open_cancel is not None:
            self._hand.cancel.set()
        with self._lock:
            if self._taken:
                return
            if self._prepared:
                self._prepared = False
                self._hand._disconnect()
            # 待机故障由界面通过 error 报告。只有退出本身失败才阻止重新连接。
            if self._hand._close_error:
                raise RuntimeError(self._hand._close_error)
