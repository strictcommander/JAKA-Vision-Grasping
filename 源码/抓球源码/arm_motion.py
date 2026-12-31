"""JAKA 2.2.7 受控直线运动。只有 move 会下发运动，所有外部位姿用毫米和度。"""

from collections import deque
from concurrent.futures import Future
from queue import Empty, Queue
from bisect import bisect_left
import ctypes as C
from dataclasses import dataclass
from math import atan2, ceil, degrees, dist, hypot, isfinite, radians, sqrt
from numbers import Real
from pathlib import Path
import sys
from threading import Event, Lock
from time import monotonic, perf_counter, sleep
from typing import TYPE_CHECKING, NamedTuple
from weakref import WeakSet

import cv2

from geometry import _rotation, orientation_difference_deg
from heights import CONTROLLER, _receive, require_controller_ip

if TYPE_CHECKING:
    from pick_clearance import GraspSpace


# 仅用于运动学预检和运行监控的采样间隔，不作为机械臂的停止点。
STEP_MM, STEP_DEG = 10., 2.
# 净空扫掠与逆解插值须对半圈边界作出同一判断。
HALF_TURN_DEG = 180. - degrees(1.e-8)
MIN_SPEED, HORIZONTAL, VERTICAL = 2., 1000., 10.
MAX_VERTICAL = 100.
# 末端姿态转速的软件上限取 SDK MoveL 默认值 180°/s，不以单个关节最高转速代替。
MIN_WRIST, MAX_WRIST, DEFAULT_WRIST = 1., 180., 5.
LINEAR_ACCELERATION = 40.  # mm/s²，独立于平移速度上限。
WRIST_ACCELERATION = 10.  # °/s²
# 本程序的试调范围。SDK 声明的是加速度单位和默认值，不等于本机的硬件限值。
MIN_LINEAR_ACCEL, MAX_LINEAR_ACCEL = 1., 1000.
MIN_WRIST_ACCEL, MAX_WRIST_ACCEL = 1., 360.
MIN_VERTICAL_ACCEL, MAX_VERTICAL_ACCEL = MIN_LINEAR_ACCEL, MAX_LINEAR_ACCEL
POS_TOL, ROT_TOL, JOINT_TOL = .5, .25, .75
# 实测反馈允许小幅抖动，与逆解精度和机械限位余量分开。
FEEDBACK_MM, FEEDBACK_DEG, FEEDBACK_JOINT = 1., .5, 1.
# 仅用于连续高处横移的在途姿态。停稳、升降和预检的角度余量仍用 FEEDBACK_DEG。
TRANSFER_ORIENTATION_DEG = 2.
# 出现波动后须及时收到下一帧，停稳及到位的要求不变。
TRANSIENT_SECONDS = .05
MAX_PICK_TILT = 20.
SETTLE_SECONDS = .6
MAX_JOINT_STEP = 10.
# 实验设备在 Cobo π 中的关节限位，正负限位对称。换设备时须核对。
JOINT_LIMITS = (360., 125., 130., 360., 120., 360.)
# 程序额外限制第 5 轴至 ±115°，不改控制器的 ±120°。规划仍须向内预留 JOINT_TOL。
MOTION_LIMITS = (*JOINT_LIMITS[:4], min(JOINT_LIMITS[4], 115.), JOINT_LIMITS[5])
MIN_MM, MIN_DEG = 1., .2
HAND_TIMEOUT = 10.


@dataclass(frozen=True)
class MotionSpeed:
    """平移和升降使用毫米，转腕使用度。速度和加速度分别按秒和秒平方计。"""
    linear: float = 10.
    wrist: float = DEFAULT_WRIST
    down: float = VERTICAL
    up: float = VERTICAL
    linear_accel: float = LINEAR_ACCELERATION
    wrist_accel: float = WRIST_ACCELERATION
    down_accel: float = LINEAR_ACCELERATION
    up_accel: float = LINEAR_ACCELERATION

    def __post_init__(self):
        for value, low, high, name, unit in (
                (self.linear, MIN_SPEED, HORIZONTAL, "末端速度", "mm/s"),
                (self.wrist, MIN_WRIST, MAX_WRIST, "转腕速度", "°/s"),
                (self.down, MIN_SPEED, MAX_VERTICAL, "下降速度", "mm/s"),
                (self.up, MIN_SPEED, MAX_VERTICAL, "上升速度", "mm/s"),
                (self.linear_accel, MIN_LINEAR_ACCEL, MAX_LINEAR_ACCEL, "末端加速度", "mm/s²"),
                (self.wrist_accel, MIN_WRIST_ACCEL, MAX_WRIST_ACCEL, "转腕加速度", "°/s²"),
                (self.down_accel, MIN_VERTICAL_ACCEL, MAX_VERTICAL_ACCEL, "下降加速度", "mm/s²"),
                (self.up_accel, MIN_VERTICAL_ACCEL, MAX_VERTICAL_ACCEL, "上升加速度", "mm/s²")):
            if isinstance(value, bool) or not isinstance(value, Real) or not low <= value <= high:
                raise ValueError(f"{name}需在 {low:g} 到 {high:g} {unit} 之间。")


class Unreachable(ValueError):
    """仅用于候选路径几何不可达。设备错误、报警和实测超限均不能换路径重试。"""


def _six(values):
    if (len(values) != 6 or any(isinstance(x, bool) or not isinstance(x, Real)
                                or not isfinite(x) for x in values)):
        raise ValueError("位姿或关节角需要六个有效数值。")
    return tuple(float(x) for x in values)


def _error(a, b):
    return dist(a[:3], b[:3]), orientation_difference_deg(a[3:], b[3:])


def pick_tilt_deg(rpy):
    """工具正 Z 轴与竖直向下的夹角，角度单位为度。"""
    x, y, z = _rotation(rpy)[:, 2]
    return degrees(atan2(hypot(x, y), -z))


def check_tip_floor(pose, tip_floor, center_offset, hand_radius):
    """按当前姿态折算至竖直指尖基准，触及桌面即拒绝。"""
    r = _rotation(pose[3:])
    if r[2,2] >= 0.:
        raise RuntimeError("工具轴未朝下，无法核实指尖离桌高度。")
    low = (pose[2] + (r @ center_offset)[2] + center_offset[2]
           - hand_radius * hypot(r[2,0], r[2,1]))
    if not low > tip_floor:
        raise RuntimeError(f"手部下缘已到桌面保护线，剩余 {low-tip_floor:.3f} mm。")


@dataclass
class _Transfer:
    """只在本次已预检的两段高处横移内共享，切换球或回程时重新建立。"""
    first_line: int | None = None  # None 尚未观察到执行，正数为首条指令，0 表示已经切段。
    queue_note: str = ""
    sync_count: int = 0
    peak_along: float = 0.
    orientation_count: int = 0
    peak_deg: float = 0.


@dataclass
class _PickGuard:
    floor_mm: float | None
    vertical: bool
    arrival_floor: float | None
    tip_floor: float | None
    center_offset: tuple | None
    hand_radius: float | None
    geometry: "GraspSpace | None" = None
    arrived: bool = False
    drift_count: int = 0
    peak_mm: float = 0.
    previous: tuple | None = None
    previous_mm: float = 0.
    transfer: _Transfer | None = None
    travel_ratio: float | None = None

    def observe(self, pose, original, remaining):
        # 先记当前实测帧。即使本帧另有高度、姿态或关节异常，日志也包含峰值。
        paired = isinstance(original, _ThroughPath)
        drift = (original.distance(pose) if paired
                 else _segment_distance(original.first, original.last, pose))
        if remaining is not original:
            drift = max(drift, _segment_distance(remaining.first, remaining.last, pose))
        if drift > FEEDBACK_MM:
            self.drift_count += 1
            self.peak_mm = max(self.peak_mm, drift)
        if self.geometry is not None:
            crossing = paired and original.side(self.previous) <= 0. < original.side(pose)
            if paired:
                # 净空要覆盖同一转角下的完整位置误差，不能只算垂直于路径的分量。
                leg = original.after if original.side(pose) > 0. else original.active
                if leg.rotating:
                    expected = leg._xyz_at(leg._progress(pose))
                    drift = max(drift, dist(expected, pose[:3]))
            self.geometry.check_feedback(self.previous, pose, max(self.previous_mm, drift),
                                         vertical=self.vertical, lifting=self.arrival_floor is not None,
                                         crossing=crossing, continuous=paired)
        self.previous, self.previous_mm = pose, drift

    def check(self, pose, *, target=False):
        if self.tip_floor is not None:
            check_tip_floor(pose, self.tip_floor, self.center_offset, self.hand_radius)
        # 低位起升只在到位后检查横移所需高度，后续停稳复核也必须满足。
        for floor in (self.floor_mm, self.arrival_floor if target or self.arrived else None):
            if floor is not None and pose[2] < floor:
                raise RuntimeError(f"工具点高度 {pose[2]:.3f} mm 低于抓球要求 {floor:.3f} mm。")
        if self.vertical:
            tilt = pick_tilt_deg(pose[3:])
            if tilt > MAX_PICK_TILT + 1.e-12:
                raise RuntimeError(f"抓球升降时工具轴倾角 {tilt:.3f}° 超过 {MAX_PICK_TILT:g}°。")


def _close(a, b):
    mm, deg = _error(a, b)
    return mm <= POS_TOL and deg <= ROT_TOL


def _joint_error(a, b):
    # 关节六可能读到 349°，不能和 -11° 当成同一机械位置。
    return max(abs(x-y) for x, y in zip(a, b))


def _check_joints(values, source, *, planned=False, reserve=False, leaving=None):
    # 不把越界角取模折回。已经贴边时，仅明确回位的首段允许单向退出余量区。
    for i, angle in enumerate(_six(values), start=1):
        limit = MOTION_LIMITS[i-1]
        if abs(angle) > limit:
            error = Unreachable if planned else ValueError
            raise error(f"{source}第 {i} 关节为 {angle:.5f}°，超出 ±{limit:g}° 软限位。")
        if (planned or reserve) and abs(angle) > limit - JOINT_TOL:
            if (leaving is not None and angle*leaving[i-1] > 0
                    and abs(angle) < abs(leaving[i-1]) < limit):
                continue
            error = Unreachable if planned else ValueError
            raise error(f"{source}第 {i} 关节为 {angle:.5f}°，距 ±{limit:g}° 软限位不足 {JOINT_TOL:g}°。")


def _segment_distance(start, end, actual):
    # 投影到有限长线段，不能仅以距起点的半径判断，避免漏掉走偏或走反。
    line = tuple(b-a for a, b in zip(start[:3], end[:3]))
    length2 = sum(d*d for d in line)
    u = sum((x-a)*d for x, a, d in zip(actual, start, line))/length2 if length2 else 0.
    t = max(0., min(u, 1.))
    nearest = tuple(x+t*d for x, d in zip(start, line))
    return dist(actual[:3], nearest)


def _segments(start, end, *, minimum=1):
    """平移直线等分，姿态按相对旋转的轴角插值，避免 ±180° 附近绕长路。"""
    mm, deg = _error(start, end)
    if deg >= HALF_TURN_DEG:
        raise Unreachable("两姿态间恰好相差 180°，不能唯一确定旋转方向。")
    n = max(minimum, ceil(mm/STEP_MM), ceil(deg/STEP_DEG))
    first = _rotation(start[3:])
    axis_angle = cv2.Rodrigues(first.T @ _rotation(end[3:]))[0]
    for i in range(1, n):
        t = i/n
        r = first @ cv2.Rodrigues(axis_angle*t)[0]
        c = hypot(r[0, 0], r[1, 0])
        if c < 1e-9:
            raise Unreachable("路径经过无法唯一表示的俯仰角。")
        rpy = (atan2(r[2, 1], r[2, 2]), atan2(-r[2, 0], c), atan2(r[1, 0], r[0, 0]))
        yield tuple(x + t*(y-x) for x, y in zip(start[:3], end[:3])) + tuple(map(degrees, rpy))
    yield end


class _Status(C.Structure):
    _fields_ = [("errcode", C.c_int), ("errmsg", C.c_char * 200),
                ("powered_on", C.c_int), ("enabled", C.c_int)]


class _Motion(C.Structure):
    _fields_ = [(name, C.c_int) for name in (
        "motion_line", "motion_line_sdk", "inpos", "err_add_line", "queue", "active_queue",
        "queue_full", "paused", "isOnLimit", "isInEstop", "isInCollision")]

    def idle(self):
        return self.inpos == 1 and self.queue == 0 and self.active_queue == 0 and not self.queue_full


class _Vector(C.Structure):
    # jktypes.h 的 CartesianPose 和 JointValue 均为六个连续的 double。
    _fields_ = [("v", C.c_double * 6)]

    @classmethod
    def pack(cls, values, xyz=0):
        return cls(tuple(values[:xyz]) + tuple(map(radians, values[xyz:])))

    def unpack(self, xyz=0):
        return _six(tuple(self.v[:xyz]) + tuple(map(degrees, self.v[xyz:])))


def _library():
    if getattr(sys, "frozen", False):
        folder = Path(sys._MEIPASS)
    else:
        folder = Path(__file__).resolve().parents[2] / "vendor" / "jaka"
    dll = C.CDLL(str(folder / "jakaAPI.dll"))
    ptr, integer, number = C.POINTER, C.c_int, C.c_double
    h, v = ptr(integer), ptr(_Vector)
    # 固定使用 C SDK 2.2.7，BOOL、JKHD、MoveMode 均为 32 位整数。
    args = {
        "create_handler": [C.c_char_p, h, integer], "destory_handler": [h],
        "get_robot_status_simple": [h, ptr(_Status)], "get_motion_status": [h, ptr(_Motion)],
        "get_program_state": [h, h], "is_in_drag_mode": [h, h], "get_rapidrate": [h, ptr(number)],
        "get_tool_id": [h, h], "get_user_frame_id": [h, h],
        "get_actual_tcp_position": [h, v], "get_actual_joint_position": [h, v],
        "kine_forward": [h, v, v], "kine_inverse": [h, v, v, v],
        "linear_move_extend_ori": [h, v, integer, integer, number, number, number,
                                   C.c_void_p, number, number],
        "motion_abort": [h], "set_network_exception_handle": [h, C.c_float, integer],
    }
    for name, params in args.items():
        fn = getattr(dll, name)
        fn.argtypes, fn.restype = params, integer
    return dll


class _Point(NamedTuple):
    pose: tuple
    joints: tuple

    def matches(self, other):
        return _close(self.pose, other.pose) and _joint_error(self.joints, other.joints) <= JOINT_TOL

    def measured_at(self, other):
        mm, deg = _error(self.pose, other.pose)
        return (mm <= FEEDBACK_MM and deg <= FEEDBACK_DEG
                and _joint_error(self.joints, other.joints) <= FEEDBACK_JOINT)


@dataclass(frozen=True, eq=False)
class _Route:
    """可重复取用的预检结果。只有签发它的连续控制器会话认可这个实例。"""
    frame: tuple
    home: _Point
    start: _Point
    segments: tuple


class _PathCheck:
    """把反馈投影到预检直线或原地转腕的旋转轴上，不在采样点停车。"""

    def __init__(self, start, parts, *, picking=False, transfer=None):
        self.nodes = [start, *parts]
        self.first, self.last = start.pose, parts[-1].pose
        self.length, self.angle = _error(self.first, self.last)
        # 小距离大角度时用转角衡量进度，避免毫米级抖动被放大成多度的姿态偏差。
        self.rotating = self.angle > ROT_TOL and self.angle/FEEDBACK_DEG > self.length/FEEDBACK_MM
        self.size = self.angle if self.rotating else self.length
        self.tol = FEEDBACK_DEG if self.rotating else FEEDBACK_MM
        self.direction = tuple(b-a for a,b in zip(self.first[:3], self.last[:3]))
        self.rotation = _rotation(self.first[3:])
        self.rv = cv2.Rodrigues(self.rotation.T @ _rotation(self.last[3:]))[0]
        self.positions = [self._progress(q.pose) for q in self.nodes]
        self.best = 0.
        self.last_joints = start.joints
        self.pending_at = None
        self.require_recovery = False
        self.picking = picking
        self.transfer = transfer

    def _progress(self, pose):
        if self.rotating:
            v = cv2.Rodrigues(self.rotation.T @ _rotation(pose[3:]))[0]
            return float((v*self.rv).sum()) * self.angle / float((self.rv*self.rv).sum())
        if self.length == 0:
            return 0.
        return sum((x-y)*d for x,y,d in zip(pose,self.first,self.direction))/self.length

    def _xyz_at(self, at):
        fraction = min(1., max(0., at/self.size)) if self.size else 1.
        return tuple(x+fraction*d for x,d in zip(self.first, self.direction))

    def _check_pose(self, pose, moving_at=None):
        at = self._progress(pose)
        distance = _segment_distance(self.first, self.last, pose)
        reverse, overshoot = self.best-at, at-self.size
        allowance = ROT_TOL if self.rotating else POS_TOL
        unit = "°" if self.rotating else " mm"
        if self.pending_at is not None:
            now = monotonic() if moving_at is None else moving_at
            if now-self.pending_at > TRANSIENT_SECONDS:
                raise RuntimeError(f"机械臂轨迹波动后，未在 {TRANSIENT_SECONDS*1000:g} ms 内收到复核反馈。")
        # 抓球运动中的侧偏只记日志。独立回位、停稳与暂停复核仍按原位置要求。
        moving = moving_at is not None and not self.require_recovery
        transient = False
        if distance > FEEDBACK_MM and not (self.picking and moving_at is not None):
            if not moving or distance > FEEDBACK_MM + POS_TOL:
                raise RuntimeError(f"机械臂偏离预检直线 {distance:.3f} mm。")
            transient = True
        if overshoot > self.tol:
            raise RuntimeError(f"机械臂越过路径终点 {overshoot:.3f}{unit}。")
        if reverse > self.tol:
            if not moving or self.pending_at is not None or reverse > self.tol + allowance:
                raise RuntimeError(f"机械臂沿路径反向运动 {reverse:.3f}{unit}。")
            transient = True
        fraction = min(1., max(0., at/self.size)) if self.size else 1.
        if self.rotating:
            xyz = self._xyz_at(at)
            combined = dist(xyz, pose[:3])
            if self.transfer is not None and moving and self.length > 0.:
                # 用沿预检直线的投影与转腕进度比较。侧偏仍独立计入净空和反馈复核。
                along = abs(sum((x-y)*d for x,y,d in zip(pose,xyz,self.direction))/self.length)
                if along > FEEDBACK_MM + 1e-9:
                    raise RuntimeError(f"机械臂平移与转腕进度不一致。沿程差 {along:.3f} mm。")
                if combined > max(FEEDBACK_MM, distance) + 1e-9:
                    self.transfer.sync_count += 1
                    self.transfer.peak_along = max(self.transfer.peak_along, along)
            elif combined > max(FEEDBACK_MM, distance) + 1e-9:
                along = abs(sum((x-y)*d for x,y,d in zip(pose,xyz,self.direction))/self.length) if self.length else 0.
                raise RuntimeError(f"机械臂平移与转腕进度不一致。沿程差 {along:.3f} mm，"
                                   f"路径偏离 {distance:.3f} mm，合计偏差 {combined:.3f} mm。")
        expected = self.rotation @ cv2.Rodrigues(self.rv*fraction)[0]
        actual = _rotation(pose[3:])
        residual = cv2.Rodrigues(expected.T @ actual)[0]
        angle = degrees(float((residual*residual).sum())**.5)
        # 只对已逐帧检查手部扫掠范围的连续横移使用在途容差，不改变进度和关节判据。
        continuous = self.transfer is not None and moving
        limit = TRANSFER_ORIENTATION_DEG if continuous else FEEDBACK_DEG
        if angle > limit + 1e-9:
            raise RuntimeError(f"手腕偏离预检姿态 {angle:.3f}°，上限 {limit:g}°。")
        if continuous and angle > FEEDBACK_DEG:
            self.transfer.orientation_count += 1
            self.transfer.peak_deg = max(self.transfer.peak_deg, angle)
        return at, distance, transient

    def _envelope_error(self, i, joints):
        left, right = self.nodes[i-1].joints, self.nodes[i].joints
        for n,(v,a,b) in enumerate(zip(joints,left,right),1):
            low, high = min(a,b)-FEEDBACK_JOINT, max(a,b)+FEEDBACK_JOINT
            if not low <= v <= high:
                return (f"第 {n} 关节偏离预检路径。实测 {v:.5f}°，第 {i} 段允许 "
                        f"{low:.5f}° 至 {high:.5f}°，超出 {max(low-v,v-high):.5f}°。")
        return None

    def check(self, point, *, moving_at=None, align=None):
        at, distance, transient = self._check_pose(point.pose, moving_at)
        for n,(v,prior) in enumerate(zip(point.joints,self.last_joints),1):
            if abs(v) > MOTION_LIMITS[n-1] - JOINT_TOL and abs(v) > abs(prior):
                raise RuntimeError(f"第 {n} 关节继续靠近软限位。")
        i = min(len(self.nodes)-1, max(1,bisect_left(self.positions, at)))
        error = self._envelope_error(i,point.joints)
        end = at
        if error:
            # TCP 先于关节读取。只核实一次是否恰好跨过一个采样分界，六轴必须同属下一段。
            if (align is None or moving_at is None or self.pending_at is not None
                    or transient or distance > FEEDBACK_MM or at < self.best
                    or i+1 >= len(self.nodes) or self._envelope_error(i+1,point.joints)):
                raise RuntimeError(error)
            try:
                joint_pose, later = align(point.joints)
                middle, _, _ = self._check_pose(joint_pose)
                end, _, _ = self._check_pose(later)
                if not (at < middle < end and self.positions[i] < middle <= self.positions[i+1]):
                    raise RuntimeError("两次实测工具位姿与关节正解未能确认跨段。")
            except TimeoutError as exc:
                raise TimeoutError(f"{error} {exc}") from exc
            except RuntimeError as exc:
                raise RuntimeError(f"{error} {exc}") from exc
        self.last_joints = point.joints
        self.require_recovery = transient
        # 保留异常反馈后的 50 ms 新鲜度检查，不要求侧偏在下一帧恢复。
        self.pending_at = moving_at if transient or distance > FEEDBACK_MM else None
        if error:
            # 复核后立即读下一帧完整状态，不在这里插入等待或后台预检。
            self.pending_at = monotonic()
        if transient:
            # 须恢复的异常帧不能刷新前进距离。抓球允许范围内的侧偏仍按投影计进度。
            return self.best
        # 运动计时报首帧的实测进度，反向保护采用已经核实的最新进度。
        progress = max(at,self.best)
        self.best = max(end,self.best)
        return progress


class _ThroughPath:
    """连续通过一个高处转腕点。实际反馈仍逐段对照原有姿态和六轴预检。"""

    rotating = False

    def __init__(self, start, incoming, outgoing, transfer):
        self.transfer = transfer
        self.before = _PathCheck(start, incoming, picking=True, transfer=transfer)
        self.after = _PathCheck(incoming[-1], outgoing, picking=True, transfer=transfer)
        self.first, self.middle, self.last = start.pose, incoming[-1].pose, outgoing[-1].pose
        # 中点平分面的正方向同时沿两条线前进；即使反馈恰好跳过中点也能切段。
        self.normal = tuple(u/self.before.length + v/self.after.length
                            for u,v in zip(self.before.direction,self.after.direction))
        self.active = self.before
        self.best = 0.

    def distance(self, pose):
        return min(_segment_distance(self.first,self.middle,pose),
                   _segment_distance(self.middle,self.last,pose))

    def side(self, pose):
        return sum((x-y)*n for x,y,n in zip(pose,self.middle,self.normal))

    def _progress(self, pose):
        return self.before._progress(pose) * self.before.length / self.before.size

    @property
    def pending_at(self):
        return self.active.pending_at

    def check(self, point, *, moving_at=None, align=None):
        if self.active is self.before and self.side(point.pose) > 0.:
            # 切段时不能清空待复查状态、靠近限位的方向或上一次实测关节。
            self.after.pending_at = self.before.pending_at
            self.after.require_recovery = self.before.require_recovery
            self.after.last_joints = self.before.last_joints
            self.active = self.after
        leg = self.active
        local = leg.check(point, moving_at=moving_at, align=align)
        offset = self.before.length if leg is self.after else 0.
        self.best = max(self.best, offset + local * leg.length / leg.size)
        return self.best


class _Controller:
    def __init__(self, frame):
        ip = require_controller_ip()
        self.frame, self.dll = frame, _library()
        # 仅登记仍被使用的路线。断开会话后，外部缓存不会持有 SDK 或句柄。
        self.routes = WeakSet()
        self.handle = C.c_int()
        self.watchdog = False
        self.valid = True
        self._check("create_handler", ip.encode("ascii"), C.byref(self.handle), 0)

    def _check(self, name, *args):
        code = getattr(self.dll, name)(*args)
        if name == "kine_inverse" and code == -4:
            raise Unreachable("JAKA 当前关节分支无逆解，错误码 -4。")
        if code:
            self.valid = False
        if code == -22:
            raise RuntimeError(f"JAKA {name} 触发控制器软限位，错误码 -22。")
        if code:
            raise RuntimeError(f"JAKA {name} 失败，错误码 {code}。")

    def _call(self, name, *args):
        self._check(name, C.byref(self.handle), *args)

    def _read(self, name, kind, *args):
        result = kind()
        self._call(name, *args, C.byref(result))
        return result

    def close(self):
        self.valid = self.watchdog = False
        self._call("destory_handler")

    def forward(self, joints):
        return self._read("kine_forward", _Vector, C.byref(_Vector.pack(joints))).unpack(3)

    def inverse(self, joints, pose):
        return self._read("kine_inverse", _Vector, C.byref(_Vector.pack(joints)),
                          C.byref(_Vector.pack(pose, 3))).unpack()

    def _status(self):
        stat = self._read("get_robot_status_simple", _Status)
        if stat.errcode:
            if stat.errcode == 0xF0003:
                self.valid = self.watchdog = False
                raise RuntimeError("JAKA 0x0F0003（983043）当前模式拒绝了指令，请核对控制器模式。")
            if stat.errcode == 0x40034:
                raise RuntimeError("第 5 关节接近 −120° 负软限位，已停止。JAKA 0x040034（262196）。")
            info = bytes(stat.errmsg).decode("utf-8", errors="replace").strip()
            raise RuntimeError(f"JAKA 报警 0x{stat.errcode:06X}（{stat.errcode}） {info}")
        if stat.powered_on != 1:
            self.valid = False
            raise RuntimeError("机械臂未上电。")
        if stat.enabled != 1:
            raise RuntimeError("机械臂未使能。")

    def actual_tcp(self):
        return self._read("get_actual_tcp_position", _Vector).unpack(3)

    def _motion_status(self):
        motion = self._read("get_motion_status", _Motion)
        if motion.isOnLimit:
            raise RuntimeError("机械臂控制器已触发软限位。")
        if motion.paused or motion.isInEstop or motion.isInCollision:
            raise RuntimeError("机械臂暂停、急停或碰撞保护。")
        if motion.inpos not in (0, 1) or motion.queue_full or motion.err_add_line:
            raise RuntimeError("机械臂运动队列异常。")
        return motion

    def sample(self, *, paired: _Transfer | None = None):
        self._status()
        if self._read("get_program_state", C.c_int).value or self._read("is_in_drag_mode", C.c_int).value:
            raise RuntimeError("机械臂有其他程序运行、暂停或处于拖动模式。")
        frame = (self._read("get_tool_id", C.c_int).value, self._read("get_user_frame_id", C.c_int).value)
        if frame != self.frame:
            raise RuntimeError("机械臂工具或用户坐标系与初始位置不符。")
        rate = self._read("get_rapidrate", C.c_double).value
        if not 0. < rate <= 1.:
            raise RuntimeError("控制器速度倍率无效或为零。")
        motion = self._motion_status()
        if paired is not None:
            # 只在已观察到第一条指令执行、紧接着切到第二条时允许一次立即复读。
            # -1 不能作为有效状态使用。复读必须仍是同一条在执行的指令，不补发动作。
            if (motion.active_queue == -1 and not motion.inpos and motion.queue == 2
                    and paired.first_line and motion.motion_line == paired.first_line + 1):
                since = monotonic()
                line = motion.motion_line
                paired.first_line = 0
                paired.queue_note = f"切段指令 {line} 的 active_queue=-1。"
                self._status()
                motion = self._motion_status()
                elapsed = monotonic() - since
                paired.queue_note += (f"复读 {elapsed*1000:.1f} ms，指令 {motion.motion_line}，"
                                      f"queue={motion.queue}，active_queue={motion.active_queue}。")
                if (elapsed > TRANSIENT_SECONDS or motion.motion_line != line or motion.inpos
                        or motion.queue not in (1, 2) or motion.active_queue != 1):
                    raise RuntimeError("机械臂运动队列异常。切段状态复核未通过。")
            elif paired.first_line is None and not motion.inpos:
                paired.first_line = (motion.motion_line if motion.motion_line > 0 and motion.queue == 2
                                     and motion.active_queue == 1 else 0)
            elif paired.first_line and (motion.inpos or motion.motion_line != paired.first_line
                                        or motion.queue != 2 or motion.active_queue != 1):
                paired.first_line = 0
        counts = (0, 1, 2) if paired is not None else (0, 1)
        if motion.queue not in counts or motion.active_queue not in counts:
            raise RuntimeError(f"机械臂运动队列异常。queue={motion.queue}，active_queue={motion.active_queue}。")
        self.tcp_since = monotonic()
        pose = self.actual_tcp()
        joints = self._read("get_actual_joint_position", _Vector).unpack()
        return _Point(pose, joints), motion.idle(), rate

    def check_mode(self):
        # 本机 1.7.1 控制器会在自动空闲时拒绝重新登记失联保护。
        # 10000 端口是只读状态流，不通过切换模式或清除报警来放行。
        state = _receive()
        mode = state["task_mode"]
        if (state["errcode"] != "0x0" or state["powered_on"] != 1 or not state["enabled"]
                or state["task_state"] not in (3,4) or state["interp_state"] != 0
                or not state["inpos"] or mode not in (1,2)
                or any(state[k] for k in ("drag_status","paused","emergency_stop","protective_stop",
                                           "on_soft_limit","curr_tcp_trans_vel"))
                or (state["current_tool_id"],state["current_user_id"]) != self.frame):
            raise RuntimeError("机械臂状态、工具或坐标系已变化，请检查是否停稳和空闲。")
        if mode == 2 and not self.watchdog:
            raise RuntimeError("当前为自动空闲，新连接无法设置断网停止。请在示教器确认手动空闲后重试。")

    def prepare_motion(self):
        if not self.valid:
            raise RuntimeError("机械臂连接失效，未发送运动指令。")
        if self.watchdog:
            return
        self.check_mode()
        try:
            self._call("set_network_exception_handle", 500., 2)
            # 现场两次收到 SDK 成功应答，但紧接着控制器报告 0x0F0003。
            self._status()
            self.check_mode()
            self._status()
        except BaseException:
            self.valid = False
            raise
        self.watchdog = True

    def start(self, pose, speed, wrist=DEFAULT_WRIST, linear_accel=LINEAR_ACCELERATION,
              wrist_accel=WRIST_ACCELERATION, *, tol=0.):
        if not 0. <= tol <= FEEDBACK_MM:
            raise ValueError("连续横移的过渡容差无效。")
        self.prepare_motion()
        # ABS=0，非阻塞。仅连续横移的第一条指令带过渡容差，结束点始终精确停稳。
        self._call("linear_move_extend_ori", C.byref(_Vector.pack(pose, 3)), 0, 0,
                   speed, linear_accel, tol, None, radians(wrist), radians(wrist_accel))

    def abort(self):
        self._call("motion_abort")
        end = monotonic() + 2.
        while monotonic() < end:
            if self._read("get_motion_status", _Motion).idle():
                return
            sleep(.04)
        raise RuntimeError("未收到机械臂停止反馈。")


def _watchdog_ready(driver):
    return driver is not None and driver.valid and driver.watchdog


class ArmConnection:
    """每个窗口独占一个 SDK 连接。各次借用都重新核对实际位姿和状态。"""

    def __init__(self):
        self._driver = None
        self._lock = Lock()

    def prepared(self):
        """只读本地连接标记，不占用正在执行任务的连接，不代替发令前复核。"""
        return _watchdog_ready(self._driver)

    def _disconnect(self):
        driver, self._driver = self._driver, None
        if driver is not None:
            driver.close()

    def acquire(self, frame):
        if not self._lock.acquire(blocking=False):
            raise RuntimeError("机械臂已有任务在执行。")
        try:
            if self._driver is not None and (not self._driver.valid or self._driver.frame != frame):
                self._disconnect()
            if self._driver is None:
                self._driver = _Controller(frame)
            return self._driver
        except BaseException:
            self._lock.release()
            raise

    def release(self):
        try:
            if not self._driver.valid:
                self._disconnect()
        finally:
            self._lock.release()

    def close(self):
        if not self._lock.acquire(blocking=False):
            raise RuntimeError("机械臂任务未结束，不能关闭连接。")
        try:
            self._disconnect()
        finally:
            self._lock.release()


class _MoveTiming:
    """只使用已有反馈，在发令和保护处理结束后才把记录交给日志队列。"""
    ORIGIN = "1 检查停稳和起点"
    PROTECTION = "2 断网自动停止保护"
    STATUS = "3 复查控制器状态"
    WAIT = "发令至检测起动"
    MOTION = "4 实际移动和转腕"
    ARRIVAL = "5 等待停稳和核对到位"
    PAUSE = "暂停与恢复"

    def __init__(self):
        self.rows = []
        self.phase = self.ORIGIN
        self.since = perf_counter()
        self.note = ""
        self.issued = self.moving = self.idle = None
        self.segment = 0

    def step(self, label, note="", *, at=None, outcome=""):
        if at is None:
            at = perf_counter()
        if self.phase:
            self.rows.append((self.phase, self.since, at, "  ".join(filter(None,(self.note,outcome)))))
        self.phase, self.since, self.note = label, at, note

    def issue(self, path, start):
        # 用原路径的投影进度，并扣除起点读数。纯转腕的进度以角度计。
        self.threshold = ROT_TOL if path.rotating else POS_TOL
        self.unit = "°" if path.rotating else " mm"
        self.origin = path._progress(start.pose)
        self.segment += 1
        self.issued = perf_counter()
        self.step(None, at=self.issued)
        self.moving = self.idle = None

    def sample(self, at, progress, idle):
        if not idle:
            self.idle = None
            if self.moving is None and progress - self.origin > self.threshold:
                self.moving = at
        elif self.moving is not None and self.idle is None:
            # 若下一帧又忙，撤回这次空闲标记；持续空闲时只把首帧作为运动结束。
            self.idle = at

    def stopped(self, next_phase, reason="", *, confirmed=True):
        stop = self.idle if self.idle is not None else perf_counter()
        prefix = f"第 {self.segment} 段  "
        if self.moving is None:
            why = prefix + "未捕获离开起点的在途反馈。" + reason
            self.rows.append((self.WAIT,None,None,why))
            self.rows.append((self.MOTION,None,None,why))
        else:
            basis = f"非空闲且沿路径前进超过 {self.threshold:g}{self.unit}"
            self.rows.append((self.WAIT,self.issued,self.moving,prefix + basis))
            if confirmed:
                end = "末段首个持续空闲反馈" if self.idle is not None else "中止调用确认空闲"
                self.rows.append((self.MOTION,self.moving,stop,
                                  prefix + f"采样估计，{basis}至{end}。{reason}"))
            else:
                self.rows.append((self.MOTION,None,None,prefix+"未确认停止。"+reason))
        self.issued = None
        self.step(next_phase,reason,at=stop)

    def finish(self, callback, error, warning=""):
        note = f"中止，{error}" if error is not None else ""
        if self.issued is not None:
            self.stopped(None,note,confirmed=False)
        self.step(None,outcome=note)
        if warning:
            label, start, end, detail = self.rows[-1]
            self.rows[-1] = (label, start, end, "  ".join(filter(None, (detail, warning))))
        # 目标已到达或某个检查提前失败，后续步骤不填虚构的零耗时。
        labels = (self.ORIGIN, self.PROTECTION, self.STATUS, self.WAIT, self.MOTION, self.ARRIVAL)
        present = {r[0] for r in self.rows}
        skipped = [(label, None, None, "未执行，"+note if note else "已在目标位置，跳过")
                   for label in labels if label not in present]
        index = next((i for i, r in enumerate(self.rows) if r[0] == self.ARRIVAL), len(self.rows))
        self.rows[index:index] = skipped
        for row in self.rows:
            callback(*row)


class _Kinematics:
    """当前抓放和下一球共用逐段逆解、关节限位、分支连续性和正解检查。"""

    def can_reach(self, pose):
        """快速筛查终点，不能代替整条路径预检。"""
        self._check()
        target = _six(pose)
        # 点位尚未选择转向。除实际关节分支外，也查询第六轴以零为参考的解，
        # 防止贴近限位时只因最近解越界就排除整个点位。绝不改写返回的关节角。
        current = tuple(self._at.joints)
        for seed in dict.fromkeys((current, (*current[:5], 0.))):
            try:
                joints = self._driver.inverse(seed, target)
                _check_joints(joints, "路径逆解", planned=True)
            except Unreachable:
                self._check()
                continue
            self._check()
            return True
        return False

    def _plan_part(self, start, target, parts, leaving=False):
        self._check()
        try:
            joints = self._driver.inverse(start.joints, target)
        except Unreachable as exc:
            raise Unreachable(f"目标 XYZ {target[0]:.2f} / {target[1]:.2f} / {target[2]:.2f} mm，{exc}") from exc
        _check_joints(joints, "路径逆解", planned=True, leaving=start.joints if leaving else None)
        jump = _joint_error(joints, start.joints)
        if jump > MAX_JOINT_STEP:
            # 仅在两端逆解都合法时沿原直线二分，避免跨分支和绕圈。
            mm, deg = _error(start.pose, target)
            if jump >= 180. or (mm < 2*MIN_MM and deg < 2*MIN_DEG):
                raise Unreachable(f"沿途关节角变化 {jump:.2f}°，可能发生翻腕、绕圈或经过奇异位形。")
            middle = next(_segments(start.pose, target, minimum=2))
            halfway = self._plan_part(start, middle, parts, leaving)
            end = self._plan_part(halfway, target, parts, leaving)
            if _joint_error(joints, end.joints) > JOINT_TOL:
                raise Unreachable("细分前后终点关节解不一致，可能发生翻腕或绕圈。")
            return end
        if not _close(target, self._driver.forward(joints)):
            raise ValueError("关节逆解未能还原目标位姿。")
        part = _Point(target, joints)
        parts.append(part)
        return part

    def _build_plan(self, current, poses, home_end, returning):
        plan = deque()
        targets = [_six(item) for item in poses]
        if (self._return_only and not returning) or (returning and not home_end):
            raise ValueError("单独回位必须以初始位置结束。")
        # 初始高度只描述回位终点。整条路径从实测位姿出发，逐段验算六关节。
        for index,target in enumerate(targets):
            parts = []
            leaving = returning and index == 0
            for pose in _segments(current.pose, target):
                current = self._plan_part(current, pose, parts, leaving)
            _check_joints(current.joints, "路径终点", planned=True)
            plan.append((target, tuple(parts)))
        if home_end and not current.matches(self.home):
            raise Unreachable("回位路径终点的工具姿态或六关节与初始记录不符。")
        return plan


class _Prediction(_Kinematics):
    """按已记录的初始位做预检。后台只有计算请求队列，接触不到运动接口。"""

    def __init__(self, arm):
        self.frame, self.home, self._at = arm.frame, arm.home, arm.home
        self._driver = self
        self._return_only = False
        self.speed_ratio = arm.speed_ratio
        self.stop = arm.stop
        self.cancel = Event()
        self.requests = Queue()
        self.issued = set()
        self.pending = None

    def _check(self):
        if self.stop.is_set() or self.cancel.is_set():
            raise InterruptedError("下一球预检已取消。")

    def _ask(self, op, *args):
        self._check()
        answer = Future()
        self.requests.put((op,args,answer))
        while True:
            self._check()
            try:
                return answer.result(timeout=.02)
            except TimeoutError:
                if answer.done():
                    return answer.result()

    def inverse(self, joints, pose):
        return self._ask("inverse",joints,pose)

    def forward(self, joints):
        return self._ask("forward",joints)

    def preflight(self, poses, *, home_end):
        self._check()
        self.pending = None
        if not home_end:
            raise ValueError("提前规划必须包含完整往返。")
        plan = self._build_plan(self.home,poses,True,False)
        if not plan:
            raise ValueError("下一球预检路线为空。")
        self.pending = _Route(self.frame,self.home,self.home,tuple(plan))

    def take_route(self):
        self._check()
        if self.pending is None:
            raise ValueError("没有可用的下一球预检路线。")
        route,self.pending = self.pending,None
        self.issued.add(route)
        return route


class Arm(_Kinematics):
    """执行完整预检或取用同一连接的预检结果，发令前都要核对实际起点。"""

    def __init__(self, home, stop_event, *, speed=MotionSpeed(), connection=None, returning=False):
        self.set_speed(speed)
        self._connection = connection
        if (home["controller_ip"] != CONTROLLER[0] or home["joint_units"] != "deg"
                or home["pose_units"] != ["mm"]*3 + ["deg"]*3):
            raise ValueError("初始位置的控制器或单位不符。")
        self.frame = home["current_tool_id"], home["current_user_id"]
        if any(type(x) is not int or x < 0 for x in self.frame):
            raise ValueError("初始位置的工具或用户坐标系编号无效。")
        self.home = _Point(_six(home["actual_position"]), _six(home["joint_actual_position"]))
        _check_joints(self.home.joints, "初始位置", reserve=True)
        self._return_only = returning
        self.stop = stop_event
        self._driver = self._at = None
        self._plan = deque()
        self._home_end = False
        self._planned_start = None
        self._executing = False
        self.verify_resume = None
        self.before_departure = None
        self.speed_ratio = None
        self._mode_read = None
        self.prediction = self._preview = None
        self.timing = self.timing_error = None
        self._next_pick = self._pick = None
        self.pick_warning = ""
        self._hand_lock = Lock()
        self._hand_pending = Event()
        self._hand_until = None
        self._hand_expired = False
        self._hand_reason = ""

    def start_prediction(self, pool, calculate):
        self._check()
        if self.prediction is not None or not self._driver.valid or self._return_only:
            raise RuntimeError("当前连接无法开始下一球预检。")
        self._preview = _Prediction(self)
        self.prediction = pool.submit(calculate,self._preview)

    def service_prediction(self, seconds):
        """只在控制线程原有等候间隙处理正逆解。每个请求前让停止和手部暂停优先。"""
        end = perf_counter()+seconds
        job = self.prediction
        while True:
            left = end-perf_counter()
            if left <= 0. or self.stop.is_set() or self._hand_pending.is_set():
                return
            if job is None or job.done():
                self._hand_pending.wait(left)
                return
            try:
                op,args,answer = self._preview.requests.get(timeout=min(left,.002))
            except Empty:
                continue
            if self._hand_pending.is_set() or self.stop.is_set() or perf_counter() >= end:
                self._preview.requests.put((op,args,answer))
                return
            try:
                if not self._driver.valid:
                    raise RuntimeError("预检中机械臂连接已失效。")
                if op == "inverse":
                    result = self._driver.inverse(*args)
                elif op == "forward":
                    result = self._driver.forward(*args)
                else:
                    raise RuntimeError("下一球预检只允许正逆解计算。")
            except Unreachable as exc:
                answer.set_exception(exc)
            except BaseException as exc:
                answer.set_exception(exc)
                raise
            else:
                answer.set_result(result)

    def finish_prediction(self, *, accept):
        """仅原连接可以登记完整路线。中止、漏抓、场景改变时直接撤销。"""
        job,preview = self.prediction,self._preview
        if job is None:
            return None
        try:
            if not accept:
                return None
            while not job.done():
                self._check()
                self.wait_hand()
                self.service_prediction(.01)
            book = job.result()
            self._check()
            if not self._driver.valid or self._driver.frame != preview.frame:
                raise RuntimeError("预检期间控制器连接或坐标系已变化。")
            for route in preview.issued:
                self._driver.routes.add(route)
            return book
        finally:
            preview.cancel.set()
            self.prediction = self._preview = None

    def pause_hand(self, reason=None):
        """手指监控线程只通知，不调用机械臂 SDK，也不等待动作结束。"""
        with self._hand_lock:
            if self._hand_until is None:
                self._hand_until = monotonic() + HAND_TIMEOUT
                self._hand_reason = str(reason or "灵巧手反馈中断")
            self._hand_pending.set()

    def resume_hand(self):
        with self._hand_lock:
            if self._hand_until is not None:
                self._hand_expired |= monotonic() >= self._hand_until
                self._hand_until = None
            # 保留待复核信号。即使失联和恢复在同一轮采样内也不能漏停。

    def wait_hand(self):
        """只在运动任务线程调用。返回本次是否执行过恢复复核。"""
        self._check()
        resumed = False
        while self._hand_pending.is_set():
            self._check()
            with self._hand_lock:
                paused = self._hand_until is not None
                if self._hand_expired or (paused and monotonic() >= self._hand_until):
                    self._hand_expired = True
                    raise TimeoutError(f"{self._hand_reason}，灵巧手未在 {HAND_TIMEOUT:g} 秒内恢复。")
                if not paused:
                    self._hand_pending.clear()
            if paused:
                self.stop.wait(.02)
                continue
            self._stationary()
            if self.verify_resume is not None:
                self.verify_resume()
            self._stationary()
            resumed = True
        return resumed

    def _check(self):
        if self.stop.is_set():
            reason = self._hand_reason + "，" if self._hand_pending.is_set() else ""
            raise InterruptedError(reason + "已请求停止机械臂。")
        if self._driver is None:
            raise RuntimeError("尚未建立机械臂会话。")

    def __enter__(self):
        if self._driver is not None or self.stop.is_set():
            raise RuntimeError("机械臂会话重复开启或已取消。")
        self._driver = (self._connection.acquire(self.frame) if self._connection is not None
                        else _Controller(self.frame))
        try:
            self._at, _ = self._stationary()
            return self
        except BaseException:
            self.__exit__(None, None, None)
            raise

    def __exit__(self, kind, exc, tb):
        self.finish_prediction(accept=False)
        self._plan.clear()
        self._next_pick = self._pick = None
        self._planned_start = None
        self._executing = False
        driver, self._driver, self._at = self._driver, None, None
        if driver:
            try:
                if self._connection is None:
                    driver.close()
                else:
                    self._connection.release()
            except Exception as close_error:
                if exc is None:
                    raise
                raise RuntimeError(f"{exc} 关闭机械臂连接失败。{close_error}") from exc

    def _sample(self, *, paths=None):
        self._check()
        paired = paths is not None and isinstance(paths[0], _ThroughPath)
        point, idle, rate = self._driver.sample(paired=paths[0].transfer) if paired else self._driver.sample()
        self.speed_ratio = rate
        if paths is not None and self._pick:
            self._pick.observe(point.pose, *paths)
        _check_joints(point.joints, "实测")
        self._check()
        return point, idle, rate

    def _stationary(self):
        point, idle, rate = self._sample()
        if self._pick:
            self._pick.check(point.pose)
        if not idle or (self._at is not None and not point.measured_at(self._at)):
            raise RuntimeError("机械臂未停稳，或位置与已检查的路径起点不符。")
        # 即使编号相同，工具或用户坐标系的定义也可能被改写。
        if (not _close(self.home.pose, self._driver.forward(self.home.joints))
                or not _close(point.pose, self._driver.forward(point.joints))):
            raise RuntimeError("实际位姿与关节正解不一致，请核对工具和用户坐标系定义。")
        self._check()
        return point, rate

    def _state(self, point):
        return dict(actual_position=list(point.pose), joint_actual_position=list(point.joints),
                    current_tool_id=self.frame[0], current_user_id=self.frame[1])

    def origin(self):
        # 从同一份已核实的起点规划，避免两次采样的微小差异。
        self._check()
        return self._state(self._at)

    def read(self):
        self.wait_hand()
        point, _ = self._stationary()
        return self._state(point)

    def check_mode(self):
        self._check()
        self._driver.check_mode()
        self._check()

    @property
    def watchdog_ready(self):
        return _watchdog_ready(self._driver)

    def prepare_standby(self):
        """空闲连接先登记断网停止。首次设置返回 True，复核已有设置返回 False。"""
        self._check()
        if self._plan or self._executing or self._mode_read is not None or self._hand_pending.is_set():
            raise RuntimeError("机械臂已有任务，不能进行待机准备。")
        self._stationary()
        first = not self._driver.watchdog
        if not first:
            # 这次无需写设置，仍须确认控制器空闲、无报警，工具及坐标系没有变化。
            self.check_mode()
        # 首次登记由控制器接口强制核实手动空闲，设置后复核，失败时废弃连接。
        self._driver.prepare_motion()
        self._stationary()
        return first

    def preflight(self, poses, home_end=False, *, returning=False):
        if self._executing and self._plan:
            raise RuntimeError("已有未执行完的路线，不能替换。")
        self._plan.clear()
        self._home_end = False
        self._planned_start = None
        self._executing = False
        start, _ = self._stationary()
        plan = self._build_plan(start,poses,home_end,returning)
        self._stationary()
        self._plan = plan
        self._home_end = home_end
        if home_end and not returning and start.measured_at(self.home):
            self._planned_start = start

    def take_route(self):
        """转存刚完成的整条抓放预检。单独回位和执行过的部分路线不可转存。"""
        self._check()
        if (not self._driver.valid or self._return_only or self._planned_start is None
                or self._executing or not self._plan):
            raise ValueError("没有可缓存的完整往返预检。")
        route = _Route(self.frame, self.home, self._planned_start, tuple(self._plan))
        self._driver.routes.add(route)
        self._plan.clear()
        self._planned_start = None
        self._home_end = False
        return route

    def route_valid(self, route):
        """不访问设备。只判断路线是否由当前连接、同一坐标系和初始位签发。"""
        return (isinstance(route, _Route) and not self._return_only and self._driver is not None
                and self._driver.valid and route in self._driver.routes
                and route.frame == self.frame == self._driver.frame and route.home == self.home)

    def read_mode_while_opening(self, executor):
        """已回位，张手期间并行接收只读状态。后台不调用机械臂运动接口。"""
        self._check()
        if self._plan or self._mode_read is not None:
            raise RuntimeError("未完成上一条路线，不能预读下一次出发状态。")
        driver = self._driver
        def read():
            driver.check_mode()
            return monotonic()
        self._mode_read = executor.submit(read)
        return self._mode_read

    def use_route(self, route, *, verify=None):
        """只装入原预检队列。每次执行仍经过实时反馈、正解与控制器模式检查。"""
        self._check()
        if self._plan:
            raise RuntimeError("已有未执行完的路线，不能替换。")
        if not self.route_valid(route):
            raise ValueError("路径预检与当前机械臂会话、坐标系或初始位不符。")
        self.wait_hand()
        pending, self._mode_read = self._mode_read, None
        # 只用本次张手期间的状态，过期重新读。故障原样上报，不用旧数据重试。
        received = pending.result() if pending is not None else None
        if received is None or monotonic() - received > .5:
            self.check_mode()
        self._check()
        if verify is not None and not verify():
            return False
        self.wait_hand()
        actual, _ = self._stationary()
        if not actual.measured_at(self.home) or not actual.measured_at(route.start):
            raise ValueError("实际位姿或关节不在缓存路线的初始位。")
        self._plan = deque(route.segments)
        self._home_end = True
        self._executing = True
        return True

    def _abort(self, reason):
        try:
            self._driver.abort()
        except Exception as abort_error:
            raise RuntimeError(f"{reason} 无法确认机械臂已停，请使用现场急停。{abort_error}") from abort_error

    def _remaining(self, start, target):
        # 暂停后以真实停点重新计算剩余整条路径，不能重发已走过的点。
        current = start
        parts = []
        try:
            for pose in _segments(current.pose, target.pose):
                current = self._plan_part(current, pose, parts)
        except Unreachable as exc:
            raise RuntimeError(f"恢复时逆解未通过。{exc}") from exc
        if not current.matches(target):
            raise RuntimeError("恢复时逆解与预检目标不一致。")
        return parts

    def set_speed(self, speed):
        if not isinstance(speed, MotionSpeed):
            raise ValueError("请指定末端和转腕速度。")
        self._speed = speed

    def guard_pick_segment(self, *, floor_mm=None, vertical=False, arrival_floor=None,
                           tip_floor=None, center_offset=None, hand_radius=None, geometry=None,
                           travel_ratio=None):
        """只约束下一次 move，包含该段的暂停、恢复和到位复核。"""
        if type(vertical) is not bool:
            raise ValueError("抓球升降标志必须为布尔值。")
        for floor in (floor_mm, arrival_floor, tip_floor):
            if floor is not None and (isinstance(floor, bool) or not isinstance(floor, Real)
                                      or not isfinite(floor)):
                raise ValueError("抓球高度下限必须为有效毫米数。")
        if tip_floor is not None or center_offset is not None or hand_radius is not None:
            if tip_floor is None or center_offset is None or hand_radius is None:
                raise ValueError("桌面保护需要同时提供指尖基准 Z、三指中心偏移和手部半径。")
            try:
                center_offset = tuple(center_offset)
            except TypeError as exc:
                raise ValueError("三指中心偏移必须为三个有效毫米数。") from exc
            if (len(center_offset) != 3 or any(isinstance(x, bool) or not isinstance(x, Real)
                                               or not isfinite(x) for x in center_offset)):
                raise ValueError("三指中心偏移必须为三个有效毫米数。")
            if (isinstance(hand_radius, bool) or not isinstance(hand_radius, Real)
                    or not isfinite(hand_radius) or hand_radius <= 0):
                raise ValueError("手部半径必须为有效正数。")
        if travel_ratio is not None and not (isfinite(travel_ratio) and travel_ratio > 0.):
            raise ValueError("分段横移的位移与转角比无效。")
        self._next_pick = _PickGuard(floor_mm, vertical, arrival_floor, tip_floor, center_offset, hand_radius,
                                     geometry, travel_ratio=travel_ratio)

    def _confirm_pick_arrival(self, point):
        if self._pick:
            self._pick.arrived = True
            self._pick.check(point.pose)

    def _align_feedback(self, joints, deadline):
        # SDK 的全状态接口已弃用。用原样读到的六轴正解，前后各有一次独立实测 TCP。
        def guard():
            self._check()
            if self._hand_pending.is_set():
                raise RuntimeError("灵巧手通信暂停，无法核对关节反馈。")
            now = monotonic()
            if now > deadline:
                raise TimeoutError("机械臂在规定时间内未到位。")
            if now-self._driver.tcp_since > TRANSIENT_SECONDS:
                raise TimeoutError(f"关节与工具位姿复核超过 {TRANSIENT_SECONDS*1000:g} ms。")
        guard()
        joint_pose = self._driver.forward(joints)
        guard()
        self._pick.check(joint_pose)
        later = self._driver.actual_tcp()
        guard()
        self._pick.check(later)
        return joint_pose, later

    def _command(self, start, target, origin, outbound):
        """连续横移的两段各按原始方向、位移和转角计算速度与超时。"""
        mm, angle = _error(start.pose, target.pose)
        dz = target.pose[2]-start.pose[2]
        speed, wrist = self._speed.linear, self._speed.wrist
        linear_accel, wrist_accel = self._speed.linear_accel, self._speed.wrist_accel
        # 前往球上方的整段去程使用末端和转腕参数，暂停恢复后仍沿用该阶段。
        # 到达悬停点后才切换到抓取下降参数。抬起、回程和单独回位保持原规则。
        if dz and not outbound:
            vertical = self._speed.up if dz > 0 else self._speed.down
            vertical_accel = self._speed.up_accel if dz > 0 else self._speed.down_accel
            # 按预检段判定纯升降，避免微小实测横向波动改变速度或加速度来源。
            if (origin[:2] == target.pose[:2] and origin[3:] == target.pose[3:]
                    and origin[2] != target.pose[2]):
                speed, linear_accel = vertical, vertical_accel
            else:
                speed = min(speed, vertical*mm/abs(dz))
                linear_accel = min(linear_accel, vertical_accel*mm/abs(dz))
        # 单独回位若从限位附近退出，保留原有的低速限制。
        if any(abs(q) > limit-JOINT_TOL for q,limit in zip(start.joints,MOTION_LIMITS)):
            speed, wrist = min(speed, VERTICAL), min(wrist, DEFAULT_WRIST)
            linear_accel = min(linear_accel, LINEAR_ACCELERATION)
            wrist_accel = min(wrist_accel, WRIST_ACCELERATION)
        if self._pick and self._pick.travel_ratio is not None:
            # 转腕与横移拆开后，横移仍受原同时运动时的速度和加速度上限约束。
            speed = min(speed, wrist*self._pick.travel_ratio)
            linear_accel = min(linear_accel, wrist_accel*self._pick.travel_ratio)
        if mm > POS_TOL and angle > ROT_TOL:
            # 同步转腕时按整段的位移与转角比限幅。纯转腕直接使用姿态参数。
            speed = min(speed, wrist*mm/angle)
            linear_accel = min(linear_accel, wrist_accel*mm/angle)
        # 短行程可能全程都在加减速，计时至少覆盖从静止加速再减速到零的时间。
        budget = 2.*max(mm/speed, angle/wrist, sqrt(mm/linear_accel), sqrt(angle/wrist_accel))
        return (speed, wrist, linear_accel, wrist_accel), budget

    def _execute(self, parts, timing=None, *, outbound=False, incoming=None):
        target = parts[-1]
        _check_joints(target.joints, "运动目标", reserve=True)
        if incoming is not None:
            guard = self._pick
            if (not guard or guard.vertical or guard.floor_mm is None or guard.arrival_floor is not None
                    or guard.geometry is None or self._return_only):
                raise ValueError("连续通过仅限完成净空预检的高处横移。")
            mid = incoming[-1]
            _check_joints(mid.joints, "转腕点", reserve=True)
            guard.check(mid.pose, target=True)
            tol = guard.geometry.blend_tolerance(self._at.pose,mid.pose,target.pose)
            if not 0. < tol <= FEEDBACK_MM:
                raise ValueError("高处转腕点没有足够的连续过渡间隙。")
        if self._pick:
            self._pick.check(target.pose, target=True)
        if timing and self._hand_pending.is_set():
            timing.step(timing.PAUSE,"发令前等待手指恢复")
        resumed = self.wait_hand()
        if timing and timing.phase == timing.PAUSE:
            timing.step(timing.ORIGIN)
        start, rate = self._stationary()
        if start.matches(target):
            self._confirm_pick_arrival(start)
            self._at = target
            if timing:
                timing.step(timing.ARRIVAL,"已在目标位置，未发令")
            return
        ready = self.watchdog_ready
        if timing:
            timing.step(timing.PROTECTION,"本连接已设置，跳过重复设置" if ready
                        else "设置断网自动停止并检查控制器")
        self._driver.prepare_motion()
        if timing:
            timing.step(timing.PAUSE if self._hand_pending.is_set() else timing.STATUS)
        resumed = self.wait_hand() or resumed
        if timing and timing.phase == timing.PAUSE:
            timing.step(timing.STATUS)
        if not self.watchdog_ready:
            raise RuntimeError("机械臂连接失效或断网停止保护未生效，未发送运动指令。")
        # 保护已在同一连接生效时，prepare_motion 只检查本地标记，不改变控制器状态。
        # 仅正常抓球段合并本段内的重复读取。首次设置、暂停恢复和独立回位仍重新采样。
        merged = self._pick is not None and not self._return_only and ready and not resumed
        if not merged:
            start, rate = self._stationary()
        elif timing:
            timing.note = "控制器状态与本段起点一并核对，已复查连接和断网停止保护标记"
        if timing:
            timing.step("装载预检和计算速度")
        if incoming is not None:
            guard.transfer = _Transfer()
            original = _ThroughPath(self._at, incoming, parts, guard.transfer)
        else:
            original = _PathCheck(self._at, parts, picking=self._pick is not None)
        remaining = original
        while True:
            if self._hand_pending.is_set():
                merged = False
                if timing and timing.phase != timing.PAUSE:
                    timing.step(timing.PAUSE,"等待手指恢复并复核停点")
                self.wait_hand()
                start, rate = self._stationary()
                original.check(start)
                if incoming is None and not start.matches(target):
                    remaining = _PathCheck(start, self._remaining(start, target), picking=self._pick is not None)
                    self._stationary()
                    if timing:
                        timing.step("恢复后计算速度")
            if start.matches(target):
                self._confirm_pick_arrival(start)
                self._at = target
                if timing:
                    timing.step(timing.ARRIVAL,"复查已到位，未再发令")
                return
            if incoming is None:
                command, budget = self._command(start, target, original.first, outbound)
            else:
                command, budget = self._command(start, mid, original.first, outbound)
                second, duration = self._command(mid, target, mid.pose, outbound)
                budget += duration
            speed, wrist, linear_accel, wrist_accel = command
            now = monotonic()
            deadline = now + 3. + budget/rate
            last_progress, last_change = remaining.best, now
            self._check()
            if self._hand_pending.is_set():
                continue
            if self.before_departure is not None:
                # 预检装载后仍可能暂停。只在第一条运动指令前复查，不在途中改道。
                self.before_departure(rate)
                self._check()
                if self._hand_pending.is_set():
                    continue
                self.before_departure = None
            if timing:
                # 表头保存面板设置，这里另记按本段升降、转腕和关节约束换算后的指令参数。
                timing.note = (f"末端 {speed:g} mm/s，{linear_accel:g} mm/s²，"
                               f"转腕 {wrist:g} °/s，{wrist_accel:g} °/s²")
                if incoming is not None:
                    timing.note += (f"，转腕中点连续通过，过渡容差 {tol:.3f} mm，"
                                    f"后段 {second[0]:g} mm/s，{second[2]:g} mm/s²")
                timing.issue(remaining,start)
            try:
                if self._pick:
                    self._pick.previous, self._pick.previous_mm = start.pose, 0.
                if incoming is not None:
                    # 只给中点设置容差。任一发令失败、取消或手部失联都中止整个队列，不补发。
                    self._driver.start(mid.pose, *command, tol=tol)
                    self._check()
                    if self._hand_pending.is_set():
                        raise RuntimeError("灵巧手通信暂停，已取消连续横移。")
                    self._driver.start(target.pose, *second)
                else:
                    self._driver.start(target.pose, *command)
                busy = False
                idle_since = None
                align = None
                if self._pick and remaining is original:
                    align = lambda joints: self._align_feedback(joints, deadline)
                while True:
                    point, idle, _ = self._sample(paths=(original, remaining))
                    if timing:
                        sampled_at = perf_counter()
                    now = monotonic()
                    if now > deadline:
                        raise TimeoutError("机械臂在规定时间内未到位。")
                    arrived = idle and (point.matches(target) or
                                        (point.measured_at(target) and (busy or not start.measured_at(target))))
                    # 已到位的空闲帧在发令循环外复核，避免向已停稳的机械臂重复发中止。
                    if self._pick and not arrived:
                        self._pick.check(point.pose)
                    moving_at = None if idle or self._hand_pending.is_set() else now
                    # 恢复后两条路径共用一次反向或非抓球波动的复核机会。
                    if remaining is not original and (remaining.require_recovery or original.require_recovery):
                        moving_at = None
                    progress = remaining.check(point, moving_at=moving_at, align=align)
                    if remaining is not original:
                        original.check(point, moving_at=moving_at)
                    if timing:
                        timing.sample(sampled_at,progress,idle)
                    if arrived:
                        self._at = target
                        break
                    if self._hand_pending.is_set():
                        if incoming is not None:
                            raise RuntimeError("灵巧手通信暂停，连续横移中止，未重发路线。")
                        break
                    if idle and busy:
                        # 队列、工具点、关节分次上报。等待反馈对齐，不补发运动。
                        if idle_since is None:
                            idle_since = now
                        if now - idle_since >= SETTLE_SECONDS:
                            break
                    elif not idle:
                        idle_since = None
                    if progress > last_progress + .01:
                        last_progress, last_change = progress, now
                    if now-last_change > 3. + .02/(rate*min(speed, wrist)):
                        raise TimeoutError("机械臂没有继续前进，已中止。")
                    busy = busy or not idle
                    if remaining.pending_at is None and original.pending_at is None:
                        if self.prediction is not None and not self.prediction.done():
                            self.service_prediction(.02)
                        else:
                            self._hand_pending.wait(.02)
            except BaseException as exc:
                self._abort(str(exc))
                if timing:
                    timing.stopped(None, f"中止，{exc}")
                raise

            if self._at is target:
                # 已收到空闲且到达终点的反馈，此后复核失败也不能给空闲控制器发中止指令。
                if timing:
                    timing.stopped(timing.ARRIVAL)
                self._confirm_pick_arrival(point)
                # 正常抓球段由 move 随即调用 read 完成停稳、实测位姿及正解核对。
                if not merged or self._hand_pending.is_set():
                    self._stationary()
                return
            if idle and busy and idle_since is not None and now - idle_since >= SETTLE_SECONDS:
                if timing:
                    timing.stopped(timing.ARRIVAL)
                mm, deg = _error(point.pose, target.pose)
                joint = _joint_error(point.joints, target.joints)
                raise RuntimeError(f"已停稳，未到目标。位置差 {mm:.2f} mm，姿态差 {deg:.2f}°，最大关节差 {joint:.2f}°。")
            self._abort(self._hand_reason)
            if timing:
                timing.stopped(timing.PAUSE, "暂停，等待手指恢复并复核停点")
            stopped, idle, _ = self._sample()
            if not idle:
                raise RuntimeError("灵巧手通信暂停后机械臂未停稳，请使用现场急停。")
            if self._pick:
                self._pick.check(stopped.pose)
            original.check(stopped)
            self._at = stopped

    def move(self, pose, *, outbound=False, via=None):
        self._pick, self._next_pick = self._next_pick, None
        self.pick_warning = ""
        callback = self.timing
        self.timing_error = None
        timing = _MoveTiming() if callback is not None else None
        error = None
        try:
            self._check()
            incoming = None
            if via is not None:
                if len(self._plan) < 2 or self._plan[0][0] != _six(via):
                    raise ValueError("转腕中点必须是当前预检路线的下一点。")
                _, incoming = self._plan.popleft()
            if not self._plan or self._plan[0][0] != _six(pose):
                raise ValueError("只允许按预检顺序移动到原目标。")
            self._executing = True
            self._planned_start = None
            _, parts = self._plan.popleft()
            self._execute(parts, timing, outbound=outbound, incoming=incoming)
            if timing and self._hand_pending.is_set():
                timing.step(timing.PAUSE, "到达后等待手指恢复")
                self.wait_hand()
                timing.step(timing.ARRIVAL, "恢复后复核到位")
            state = self.read()
            if self._home_end and not self._plan:
                actual = _Point(state["actual_position"], state["joint_actual_position"])
                if not actual.measured_at(self.home):
                    raise RuntimeError("实测工具位姿或六关节未回到初始记录。")
            return state
        except BaseException as exc:
            error = exc
            self._plan.clear()
            raise
        finally:
            guard, self._pick = self._pick, None
            if guard and guard.drift_count:
                # 运动中只累计读数，停稳或中止后统一写入日志。
                self.pick_warning = (f"轨迹偏离超过 {FEEDBACK_MM:g} mm 共 {guard.drift_count} 帧，"
                                     f"最大 {guard.peak_mm:.3f} mm。")
            if guard and guard.transfer:
                transfer = guard.transfer
                self.pick_warning += transfer.queue_note
                if transfer.sync_count:
                    self.pick_warning += (f"转腕同步复核 {transfer.sync_count} 帧，"
                                          f"最大沿程差 {transfer.peak_along:.3f} mm。")
                if transfer.orientation_count:
                    self.pick_warning += (f"连续横移姿态复核 {transfer.orientation_count} 帧，"
                                          f"最大偏差 {transfer.peak_deg:.3f}°，"
                                          f"上限 {TRANSFER_ORIENTATION_DEG:g}°。")
            if timing:
                try:
                    timing.finish(callback, error, self.pick_warning)
                except Exception as exc:
                    self.timing_error = str(exc)
