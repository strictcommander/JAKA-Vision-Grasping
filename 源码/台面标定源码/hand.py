"""DexHand-021S 三指试验。每次独立连接，只有界面持续授权才增加目标。"""

import ctypes as c
from datetime import datetime
from math import isfinite
import os
from pathlib import Path
import sys
from time import monotonic, sleep


ID, FIRMWARE = 1, 0x6A07
FINGERS = (1, 2, 3)
RUN, PAUSE, STOP, CANCEL, BLOCKED, INSPECT = range(6)
STEP_TIME = 0.25
STEP_DEG = 0.5
LINK_TIMEOUT = 0.15
CHECK_INTERVAL = 0.25
INSPECT_TIME = 2.0
# 本机三指伸直时的实测起点。角度上报为整度，伸直静置时曾变化 1°。
ZERO_DEG = (17., 7., 12.)
ZERO_TOL = 1.0
SETTLE_TIME = 0.5
# 空载实测目标 37/27/32 时反馈 33/23/30。跟踪偏差与停滞要分别限制。
MAX_LEAD = 4.0
MAX_NO_PROGRESS = 3.0
MAX_ANGLE = 75.0
# 0x66 的第二个参数是驱动器的力矩设定，不能当成牛顿读数。
DRIVE_MAX = {"baseball": 230, "tennis": 220, "pingpong": 200}


def valid_current_limits(limits):
    """三指必须使用同一套已知保护值。读到原厂设置时仍按原厂上限保护。"""
    return (len(limits) == len(FINGERS) and all(type(v) is int for v in limits)
            and tuple(limits) in ((250,)*3, (500,)*3))


def sdk_folder():
    if getattr(sys, "frozen", False):
        return Path(sys._MEIPASS) / "hand_sdk"
    return Path(__file__).resolve().parents[2] / "vendor" / "dexhand"


class Hand:
    """只在子进程中装载厂商库。使用厂商 Python SDK 对应的 C 接口。"""

    send_gap = 0.02  # 单指发令后的间隔。标定程序沿用原来的 20 ms。

    def __init__(self):
        self.listening = self.streaming = False
        self.ptr = None

    def connect(self):
        path = sdk_folder()
        os.chdir(path)
        self.dll_dir = os.add_dll_directory(str(path))
        dll = self.dll = c.CDLL(str(path / "dexhand.dll"))
        ptr, byte, short = c.c_void_p, c.c_ubyte, c.c_short

        def bind(name, result, *args):
            func = getattr(dll, name + "_021s")
            func.argtypes, func.restype = args, result
            return func

        create = bind("create", ptr, byte, byte)
        self.listen = bind("listen", None, ptr, c.c_bool)
        self.stream = bind("enable_realtime_response", None, ptr, byte, c.c_bool)
        identity = bind("get_device_id", byte, ptr, byte)
        self.version = bind("get_firmware_version", c.c_ushort, ptr, byte)
        self.move = bind("move_finger", None, ptr, byte, short, short, byte, c.c_uint, byte)
        self.get = {name: bind("get_" + name, kind, ptr, byte, byte) for name, kind in (
            ("safe_current", c.c_ushort), ("safe_temperature", byte), ("error_code", byte),
            ("motor_current", short), ("motor_velocity", short), ("motor_temperature", byte),
            ("joint_degree", c.c_float), ("normal_pressure", c.c_float))}
        self.ptr = create(42, 0)  # ZLG USBCANFD-100U-mini
        if not self.ptr:
            raise RuntimeError("无法打开灵巧手的 USB 适配器。")
        self.listen(self.ptr, True)
        self.listening = True
        if identity(self.ptr, 0) != ID:
            raise RuntimeError("未连接指定的 021S，请检查电源和 USB。")
        self.confirm_link()
        self.limits = self.values("safe_current")
        self.temps = self.values("safe_temperature")
        if not valid_current_limits(self.limits) or not all(55 <= t <= 85 for t in self.temps):
            raise RuntimeError("灵巧手的保护参数与试验设置不符，未更改设备。")
        sleep(0.15)
        if any(self.values("motor_temperature")):
            raise RuntimeError("灵巧手已有反馈流，请检查其他控制程序。")
        self.stream(self.ptr, ID, True)
        self.streaming = True
        sleep(0.2)

    def values(self, key):
        return [self.get[key](self.ptr, i, ID) for i in FINGERS]

    def confirm_link(self):
        # 开启自动上报后，单次同步查询可能约 32 ms 就返回 0。
        # 只在同一 150 ms 时限内等待有效应答。不能用上次的版本放行新动作。
        deadline = monotonic() + LINK_TIMEOUT
        while monotonic() < deadline:
            version = self.version(self.ptr, ID)
            if monotonic() >= deadline:
                break
            if version == FIRMWARE:
                return
            if version != 0:
                raise RuntimeError(f"灵巧手固件不符，收到 0x{version:04X}，预期 0x{FIRMWARE:04X}。")
            sleep(0.01)
        raise RuntimeError("灵巧手 150 ms 内未有效应答，请检查手的电源、CAN 线和 USB。")

    def read(self, verify=True):
        deadline = monotonic() + LINK_TIMEOUT
        if verify:
            self.confirm_link()
        # 实测运动后可能短暂读到全零的无效状态。
        # 在读取前后都核对温度，确认有完整状态才准使用角度（包括真实的 0°）。
        while monotonic() < deadline:
            errors = self.values("error_code")
            if any(errors):
                raise RuntimeError(f"灵巧手报告故障，三指错误码 {errors}。")
            temp = self.values("motor_temperature")
            angles = self.values("joint_degree")
            currents = self.values("motor_current")
            pressure = self.values("normal_pressure")
            velocity = self.values("motor_velocity")
            after = self.values("motor_temperature")
            if any(max(a, b) >= limit for a, b, limit in zip(temp, after, self.temps)):
                raise RuntimeError(f"电机温度超限，三指温度 {temp} / {after} °C。")
            if any(abs(v) >= limit for v, limit in zip(currents, self.limits)):
                raise RuntimeError(f"电流达到保护上限，三指电流 {currents} mA，停止加载。")
            if all(temp) and all(after) and monotonic() < deadline:
                return dict(angles_deg=angles, currents_ma=currents, normal_raw_n=pressure,
                            temperature_c=after, velocity_raw=velocity)
            sleep(0.005)
        raise RuntimeError("150 ms 内未收到完整的三指状态，已停止发送指令。")

    def send(self, finger, angle, setting):
        # 单次仅发一个已检查的绝对目标，不使用延迟队列，不操作第 4 轴。
        if finger not in FINGERS or not 0 <= angle <= MAX_ANGLE or not 200 <= setting <= 230:
            raise ValueError("指令超出三指试验范围。")
        self.move(self.ptr, finger, round(angle * 10), setting, 0x66, 0, ID)
        # 由电脑控制指间间隔，不向设备预排队。下一指发送前会重新检查暂停和停止。
        sleep(self.send_gap)

    def fresh(self):
        # 厂商的 C 接口不提供状态时间戳。重新建立只读反馈会话，
        # 确认新实例从无温度缓存到收到有效上报，避免保存断流前的缓存。
        previous = (tuple(self.limits), tuple(self.temps))
        self.close()
        self.connect()
        if previous != (tuple(self.limits), tuple(self.temps)):
            raise RuntimeError("重连后保护参数发生变化，未继续动作。")
        return self.read()

    def close(self):
        try:
            if self.streaming:
                self.stream(self.ptr, ID, False)
                self.streaming = False
        finally:
            if self.listening:
                self.listen(self.ptr, False)
                self.listening = False
            if hasattr(self, "dll_dir"):
                self.dll_dir.close()


def at_zero(sample):
    return (len(sample["angles_deg"]) == 3
            and all(abs(a - z) <= ZERO_TOL for a, z in zip(sample["angles_deg"], ZERO_DEG))
            and not any(sample["velocity_raw"])
            and all(abs(v) <= 10 for v in sample["currents_ma"]))


class Trial:
    """三指共用一次加载进度，停止时保留最后下达的目标和实际反馈。"""

    def __init__(self, ball, limits, homing=False):
        self.homing = homing
        self.maximum = DRIVE_MAX[ball]
        self.limits = limits
        self.start = self.targets = None
        self.changed = False
        self.peak = [0, 0, 0]
        self.steps = 0
        self.setting = 200
        self.next_finger = 0
        self.drives = [0, 0, 0]
        self.reason = ""

    def update(self, sample):
        angles = sample["angles_deg"]
        currents = sample["currents_ma"]
        if len(angles) != 3 or not all(isfinite(a) and 0 <= a <= MAX_ANGLE for a in angles):
            raise RuntimeError("三指角度反馈无效。")
        if len(currents) != 3 or any(abs(v) >= limit for v, limit in zip(currents, self.limits)):
            raise RuntimeError("电流达到保护上限，停止加载。")
        if not all(isfinite(v) for v in sample["normal_raw_n"]):
            raise RuntimeError("指尖接口读数异常。")
        self.peak = [max(a, abs(b)) for a, b in zip(self.peak, currents)]
        if self.start is None:
            self.start = list(angles)
            self.initial_ma = list(currents)
            self.targets = [round(a, 1) for a in angles]
            self.best = list(angles)
            self.last_progress = self.targets.copy()
        elif self.steps and (angles != self.start or currents != self.initial_ma):
            self.changed = True
        for i, a in enumerate(angles):
            # 发送后到下一帧到达前，允许本次 0.5° 的在途指令。
            if abs(a - self.targets[i]) > MAX_LEAD + STEP_DEG:
                raise RuntimeError(f"{i+1} 号手指偏离目标过大，已停止。")
            if self.homing and a < ZERO_DEG[i] - ZERO_TOL:
                raise RuntimeError(f"{i+1} 号手指已越过零位，已停止。")
            if (a < self.best[i] if self.homing else a > self.best[i]):
                self.best[i] = a
                self.last_progress[i] = self.targets[i]
        self.sample = sample

    def advance(self, send, allowed=lambda: True):
        # 暂停若发生在三指指令之间，继续时只补齐这个小步尚未发送的手指。
        targets = self.targets.copy()
        for i in range(self.next_finger, 3):
            if self.homing:
                # 只张开尚未回到零位的手指。不能为追赶旧目标反向收紧。
                actual = self.sample["angles_deg"][i]
                if actual <= ZERO_DEG[i] + ZERO_TOL:
                    continue
                targets[i] = max(ZERO_DEG[i], round(min(actual, targets[i]) - STEP_DEG, 1))
            else:
                targets[i] = round(targets[i] + STEP_DEG, 1)
        if max(targets) > MAX_ANGLE:
            self.reason = "已到手指行程上限"
        else:
            for finger, target, actual in zip(FINGERS, targets, self.sample["angles_deg"]):
                if (abs(self.targets[finger - 1] - actual) > MAX_LEAD
                        or abs(target - actual) > MAX_LEAD + STEP_DEG
                        or abs(target - self.last_progress[finger - 1]) > MAX_NO_PROGRESS):
                    self.reason = f"{finger} 号手指未跟上目标"
                    break
        if self.reason:
            return False
        setting = 200 if self.homing else min(self.maximum, 200 + self.steps)
        for i in range(self.next_finger, 3):
            if targets[i] == self.targets[i]:
                continue
            if not allowed():
                return False
            send(FINGERS[i], targets[i], setting)
            self.drives[i] = setting
            self.targets[i] = targets[i]
            self.next_finger = i + 1
        self.next_finger = 0
        self.setting = setting
        self.steps += 1
        return True

    def record(self):
        if self.homing:
            raise ValueError("归零不生成抓取记录。")
        if not self.steps:
            raise ValueError("尚未加载，不生成记录。")
        if not self.changed:
            raise ValueError("没有检测到手指角度或电流变化，未保存。")
        feedback = {key: self.sample[key] for key in ("angles_deg", "currents_ma", "normal_raw_n")}
        return dict(**feedback, start_deg=self.start, target_deg=self.targets, peak_ma=self.peak,
                    drive_setting=max(self.drives), drive_by_finger=self.drives, limit_ma=self.limits, control_mode="0x66",
                    force_verified=False, firmware=hex(FIRMWARE),
                    recorded_at=datetime.now().astimezone().isoformat(timespec="milliseconds"))


def run_trial(ball, control, pulse, output, homing=False, factory=Hand):
    """独立进程只执行当前一次试验。中断或退出均不复位、不清除保护。"""
    hand = factory()
    result = None
    try:
        hand.connect()
        trial = Trial(ball, hand.limits, homing)
        last = sent = check_at = monotonic()
        inspect_until = last + INSPECT_TIME
        due = None
        previous = None
        stable_since = None
        end_wait = None
        while True:
            if control.value == CANCEL:
                break
            # 状态来自 50 Hz 上报。定期检查在线状态，每次加力前必须重新确认。
            now = monotonic()
            step = (control.value == RUN and previous == RUN and not trial.reason
                    and due is not None and now >= due)
            verify = step or now >= check_at
            sample = hand.read(verify=verify)
            now = monotonic()
            if verify:
                check_at = now + CHECK_INTERVAL
            if now - pulse.value > 0.5 or now - last > 0.25:
                raise RuntimeError("界面或设备反馈中断，停止加载。")
            last = now
            trial.update(sample)
            mode = control.value
            if mode == INSPECT:
                if now >= inspect_until and verify:
                    result = ("inspection", sample)
                    break
                sleep(0.02)
                continue
            if mode == STOP:
                if homing or not trial.steps:
                    result = ("cancel", None)
                    break
                sample = hand.fresh()
                trial.update(sample)
                if any(sample["velocity_raw"]):
                    raise RuntimeError("停止后仍有电机速度反馈，请确认手指已停稳。")
                if control.value == STOP:
                    result = ("saved", trial.record())
                break
            if mode == CANCEL:
                break
            if previous != mode:
                due = now + STEP_TIME
                stable_since = end_wait = None
            if homing and mode == RUN:
                if at_zero(sample):
                    if stable_since is None:
                        stable_since = now
                    if now - stable_since >= SETTLE_TIME and verify:
                        final = hand.fresh()
                        trial.update(final)
                        if not at_zero(final):
                            raise RuntimeError("复查时手指离开零位，未允许加载。")
                        if control.value == RUN and monotonic() - pulse.value <= 0.5:
                            result = ("homed", final)
                        break
                    step = False
                else:
                    stable_since = None
                    # 指令已经走完但反馈仍不合格时，禁止反复驱动或误判完成。
                    if all(t <= z or a <= z + ZERO_TOL for t, a, z in
                           zip(trial.targets, sample["angles_deg"], ZERO_DEG)):
                        if end_wait is None:
                            end_wait = now
                        if now - end_wait >= 2.0:
                            raise RuntimeError("三指未在零位停稳，未允许加载。")
                        step = False
                    else:
                        end_wait = None
            if mode == RUN and step:
                if not homing and not any(trial.drives) and not at_zero(sample):
                    raise RuntimeError("三指未在零位停稳，请重新归零。")
                def allowed():
                    t = monotonic()
                    return control.value == RUN and t - pulse.value <= 0.5 and t - last <= LINK_TIMEOUT
                trial.advance(hand.send, allowed)
                if homing and trial.reason:
                    raise RuntimeError(f"归零未完成，{trial.reason}。")
                due = now + STEP_TIME
            if previous != mode or now - sent >= 0.1:
                output.send(("feedback", (sample, trial.setting, trial.steps, trial.reason)))
                sent = now
            previous = mode
            sleep(0.01)
    except Exception as exc:
        result = ("error", str(exc))
    finally:
        try:
            hand.close()
        except Exception as exc:
            result = ("error", f"断开灵巧手失败。{exc}")
        if result is not None:
            output.send(result)
        output.close()
