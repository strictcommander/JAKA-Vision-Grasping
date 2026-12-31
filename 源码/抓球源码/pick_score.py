"""两分钟自动抓取。只预测可争取的分数，不把手指受阻或松手当成实际得分。"""
from dataclasses import dataclass
from itertools import permutations
from math import dist, fsum, sqrt

import numpy as np

from arm_motion import _error
from ball_vision import grid_geometry
from geometry import _rotation
from grip_motion import CONTACT_WAIT


ROUND_SECONDS = 120.
PICK_POINTS = 5
DROP_POINTS = 3
DROP_DISTANCE_MM = 100.
# 给四段运动的停稳、相机复核和松手预留时间，按已有整轮日志取整。
SEGMENT_CHECK = .4
HAND_AND_CHECK = 1.6
RELEASE = 1.6


def home_xy(session, home):
    """把初始位三指中心投影到相机使用的台面坐标系。"""
    t = session.result
    offset = np.asarray(t["tcp_to_center_tool_mm"])
    pose = home["actual_position"]
    xy = pose[:2] + ((_rotation(pose[3:]) - _rotation(t["reference_pose"][3:])) @ offset)[:2]
    matrix = np.asarray(t["matrix_mm"])
    point = np.linalg.solve(matrix[:2,:2],xy-matrix[:2,2])
    if not np.isfinite(point).all():
        raise ValueError("无法计算放球点到九宫格的距离。")
    return point


def drop_distance(session, home):
    """以三指中心在台面的投影计算到九宫格外边的最近距离，格内记为零。"""
    point = home_xy(session, home)
    origin, to_cell, grid = grid_geometry(session.table())
    pos = to_cell @ (point-origin)
    if np.all((0. <= pos) & (pos <= 3.)):
        return 0.
    ring = grid[[0,0,3,3,0],[0,3,3,0,0]]
    def nearest(a,b):
        d = b-a
        return dist(point,a+d*np.clip((point-a)@d/(d@d),0.,1.))
    return min(nearest(a,b) for a,b in zip(ring,ring[1:]))


def segment_seconds(a, b, speed, *, outbound=False, rate=1., travel_ratio=None):
    """同一路段的平移、升降和转腕同步起停，按三角或梯形速度曲线估时。"""
    if not 0. < rate <= 1.:
        raise ValueError("控制器速度倍率无效。")
    mm, deg = _error(a,b)
    dz = b[2]-a[2]
    velocity = [deg/speed.wrist]
    accel = [deg/speed.wrist_accel]
    if travel_ratio is not None:
        velocity.append(mm/(speed.wrist*travel_ratio))
        accel.append(mm/(speed.wrist_accel*travel_ratio))
    if not dz or outbound or a[:2] != b[:2] or a[3:] != b[3:]:
        velocity.append(mm/speed.linear)
        accel.append(mm/speed.linear_accel)
    if dz and not outbound:
        velocity.append(abs(dz)/(speed.up if dz > 0. else speed.down))
        accel.append(abs(dz)/(speed.up_accel if dz > 0. else speed.down_accel))
    v, acc = max(velocity), max(accel)
    return (2*sqrt(acc) if v <= sqrt(acc) else v+acc/v)/rate + SEGMENT_CHECK


@dataclass(frozen=True)
class Timing:
    lift: float
    release: float


def estimate(plan, profile, speed, back, grip_speed, *, rate=1.):
    elapsed = HAND_AND_CHECK
    start = plan.home
    for end in plan.outbound():
        elapsed += segment_seconds(start,end,speed,rate=rate,travel_ratio=plan.travel_ratio,
                                   outbound=start[:2]!=end[:2] or start[3:]!=end[3:])
        start = end
    elapsed += segment_seconds(start,plan.pick,speed,rate=rate)
    travel = max(b-a for a,b in zip(profile.start_deg,profile.target_deg))
    elapsed += travel/grip_speed + CONTACT_WAIT
    # 提起后才计抓到，缺少实物确认时界面只显示预估。
    route = plan.inbound()
    lifted = elapsed + segment_seconds(plan.pick,route[0],back,rate=rate)
    elapsed = lifted
    for a,b in zip(route,route[1:]):
        elapsed += segment_seconds(a,b,back,rate=rate,travel_ratio=plan.travel_ratio)
    return Timing(lifted,elapsed+RELEASE)


@dataclass(frozen=True)
class Schedule:
    order: tuple
    points: int
    seconds: float


def choose(names, timings, available, drop_mm, *, tried=()):
    """枚举每种顺序及其可行前缀。每次只采用第一步，回位后按实景重新计算。"""
    bonus = DROP_POINTS if drop_mm > DROP_DISTANCE_MM else 0
    best = Schedule((),0,0.)
    best_key = (0,0.,0,0.)
    for order in permutations(names):
        left = frozenset(names)
        elapsed = early = 0.
        times = []
        points = 0
        for i, name in enumerate(order):
            duration = timings.get((left,name))
            if duration is None or elapsed+duration.lift > available:
                break
            points += PICK_POINTS
            early += elapsed+duration.lift
            times.append(duration.release)
            elapsed = fsum(times)
            if elapsed <= available:
                points += bonus
                early += elapsed
            # 同分优先本轮没试过的球，再比较整轮用时和得分先后。
            key = (-points, order[0] in tried, elapsed, early)
            if key < best_key:
                best = Schedule(order[:i+1],points,elapsed)
                best_key = key
            left = left-{name}
    return best
