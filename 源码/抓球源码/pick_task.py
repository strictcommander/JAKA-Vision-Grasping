"""用户点选后的一次抓放。收紧正常结束后保持末次指令，核实回位后才松手。"""
from dataclasses import dataclass, field, replace
from datetime import datetime
import json
from math import cos, dist, isfinite, radians, sin
from pathlib import Path
import re
from time import monotonic

import numpy as np

from arm_motion import (MotionSpeed, HALF_TURN_DEG, MAX_PICK_TILT, pick_tilt_deg, check_tip_floor,
                        FEEDBACK_MM, FEEDBACK_DEG, Arm, _Point, Unreachable,
                        _check_joints, _close, _error, _segments)
from ball_vision import DIAMETER, MAX_DRIFT_MM, needs_clearance
from geometry import _rotation, orientation_difference_deg, over_error_limit
from grip_motion import FINGERS, Gripper, load_profiles
from heights import BALLS, CONTROLLER
from heights import _receive
from pick_offsets import DEFAULTS
from pick_score import segment_seconds
from pick_clearance import (Blocked, PLANNED_OVERLAP_MM, GraspSpace, HAND_RADIUS, TRAVEL_RESERVE, _sweep, _overlap,
                            inclined_rpy, split_turns, tip_limit)
from registration import write_new, stamp

GAP = 20
AIR_GAP = 15
Z_STEP = 5.
CENTER_TOLERANCE_MM = 5.
FRESH = 0.8
FRAME_WAIT = 1.5
HOME_NAME = re.compile(r"初始位置_\d{8}_\d{6}_\d{6}\.json")


def center_feedback_mm(session):
    """为 TCP 实测位置误差和工具转动带来的三指中心偏差留出余量。"""
    radius = float(np.linalg.norm(session.result["tcp_to_center_tool_mm"]))
    return FEEDBACK_MM + 2.*radius*sin(radians(FEEDBACK_DEG)/2.)


def center_allowance_mm(plan, feedback):
    """先扣除反馈误差，再由三维中心偏差上限求允许的水平漂移。"""
    radius = CENTER_TOLERANCE_MM - feedback
    up = getattr(plan,"height_adjust_mm",0.)
    shift = getattr(plan,"shift_mm",0.)
    if not (0. <= up <= CENTER_TOLERANCE_MM and 0. <= shift <= radius <= CENTER_TOLERANCE_MM):
        raise Blocked("抓取中心偏差已超出允许范围。")
    if up:
        if plan.geometry is None or feedback < FEEDBACK_MM + plan.geometry.center_swing - 1.e-9:
            raise Blocked("无法核实上调后的三指中心偏差。")
        radius = plan.geometry.drift_allowance(radius,up,pick_tilt_deg(plan.pick[3:]))
    remaining = radius - shift
    if not remaining >= -1.e-9:
        raise Blocked("抓取中心偏差已超出允许范围。")
    return max(0.,remaining)


def frame(obj):
    return obj['current_tool_id'], obj['current_user_id']


def load_home(root):
    folder = Path(root) / "初始位置"
    source = max((p for p in folder.glob("初始位置_*.json") if HOME_NAME.fullmatch(p.name)), default=None)
    if not source:
        raise ValueError("未找到初始位置记录。")
    return validate_home(json.loads(source.read_text(encoding="utf-8")))


def validate_home(h):
    if (h['schema_version'] != 1 or h['controller_ip'] != CONTROLLER[0] or
            h['pose_units'] != ['mm']*3 + ['deg']*3 or h['joint_units'] != 'deg' or
            len(h['samples']) != 5 or any(type(n) is not int or n < 0 for n in frame(h))):
        raise ValueError("初始位置的设备、单位或采样信息有误。")
    previous = None
    for i, row in enumerate(h['samples']):
        when = datetime.fromisoformat(row['recorded_at'])
        if (when.tzinfo is None or previous and when <= previous or frame(row) != frame(h)
                or i == 4 and any(h[k] != row[k] for k in (
                    'actual_position','joint_actual_position','recorded_at'))):
            raise ValueError("初始位置和停稳采样不一致。")
        previous = when
        for key in ('actual_position', 'joint_actual_position'):
            v = row[key]
            if len(v) != 6 or any(type(x) not in (float, int) or not isfinite(x) for x in v):
                raise ValueError("初始位置采样缺失或未停稳。")
        for prior in h['samples'][:i]:
            if (not _close(prior['actual_position'], row['actual_position'])
                    or max(abs(x-y) for x,y in zip(prior['joint_actual_position'],
                                                   row['joint_actual_position'])) > .25):
                raise ValueError("初始位置采样缺失或未停稳。")
    return h


def measure_home(home, profiles, cancel):
    """重复读取控制器主动推送的实际值。此功能不建立运动会话。"""
    rows = []
    for i in range(5):
        if cancel.wait(.15 if i else 0):
            raise InterruptedError("已取消记录。")
        d = _receive()
        if (d['errcode'] != '0x0' or d['powered_on'] != 1 or d['enabled'] is not True
                or any(d[k] for k in ('drag_status', 'emergency_stop','protective_stop',
                                     'on_soft_limit','curr_tcp_trans_vel','paused'))
                or d['inpos'] is not True or frame(d) != frame(home)):
            raise ValueError("请检查工具、坐标系，结束拖动并停稳。")
        row = {k:d[k] for k in ("actual_position","joint_actual_position","current_tool_id","current_user_id")}
        row["recorded_at"] = datetime.now().astimezone().isoformat(timespec="microseconds")
        rows.append(row)
    proposal = validate_home(dict(schema_version=1,controller_ip=CONTROLLER[0],
        pose_units=['mm']*3+['deg']*3,joint_units='deg',samples=rows,**rows[-1]))
    if cancel.is_set():
        raise InterruptedError("已取消记录。")
    _check_joints(proposal["joint_actual_position"], "初始位置")
    return proposal


def save_home(root, old, proposal):
    if old != load_home(root):
        raise ValueError("初始位置已更新，请重新读取。")
    path = Path(root) / "初始位置" / ("初始位置_" + stamp() + ".json")
    write_new(path,json.dumps(validate_home(proposal),ensure_ascii=False,indent=2,allow_nan=False).encode("utf-8"))
    if load_home(root) != proposal:
        raise ValueError("初始位置已保存，但当前最新记录已变化，请核对。")


def at_home(state, home):
    actual = _Point(state["actual_position"], state["joint_actual_position"])
    goal = _Point(home["actual_position"], home["joint_actual_position"])
    return frame(state) == frame(home) and actual.measured_at(goal)


def elevated(pose, z):
    return tuple(pose[:2]) + (z,) + tuple(pose[3:])


def vertical(rpy):
    return orientation_difference_deg(rpy, (180., 0., rpy[2]))


def pick_z(profiles, name, offsets=DEFAULTS):
    # 计算应用本球手动修正后的竖直抓取高度。
    return profiles[name].z_mm - offsets[name].down_mm


def _check_heights(profiles, offsets=DEFAULTS):
    if set(profiles) != set(BALLS) or any(
            not isfinite(p.z_mm) or pick_z(profiles, name, offsets) <= 0 for name, p in profiles.items()):
        raise ValueError("三球高度无效。")


def _return_route(arm, state, home, profiles, check_path):
    current, goal = tuple(state["actual_position"]), tuple(home["actual_position"])
    minimum = max(p.z_mm for p in profiles.values()) + GAP

    def routes():
        # 空手单独回位。低处先离开台面，高处可在移动中直接恢复记录的姿态。
        if current[2] >= minimum:
            yield (goal,)
        high = max(minimum, goal[2], current[2])
        levels = list(_levels(high,minimum))
        for delta in sorted(range(-175,180,5),key=abs):
            yaw = (current[5]+delta+180)%360-180
            for level in levels:
                if current[2] >= minimum:
                    point = _midpoint(current,goal,level,yaw)
                else:
                    point = (*current[:2],level,180.,0.,yaw)
                if not _close(current,point) and not _close(goal,point) and arm.can_reach(point):
                    yield (point,goal)

    failure = None
    for path in routes():
        try:
            check_path(path)
            arm.preflight(path,home_end=True,returning=True)
        except (Unreachable, Blocked) as exc:
            failure = exc
        else:
            return path
    if failure:
        raise failure
    raise Unreachable("从当前姿态找不到满足六轴限位的回位路径。")


class PendingFrame(ValueError):
    """短时遮挡或画面尚未稳定。在停点等待新帧，不使用过期坐标。"""


def _camera_ready(scene, now=None):
    age = (monotonic() if now is None else now) - scene.at if scene is not None else None
    if age is not None and FRESH < age < FRAME_WAIT:
        raise PendingFrame("正在等待相机更新。")
    if age is None or not 0 <= age <= FRESH:
        raise ValueError("没有新鲜的相机画面。")


def _fresh(scene, now=None, *, only=None):
    _camera_ready(scene, now)
    if getattr(scene, "locked", False):
        raise PendingFrame("正在等待下一轮球位识别。")
    if only is not None and getattr(scene,"target_issues",None) is not None:
        if only in scene.target_issues:
            raise ValueError(scene.target_issues[only])
    elif scene.issues:
        raise ValueError(scene.issues[0])


def _target(scene, ball):
    target = scene.balls.get(ball)
    if not target or not target.stable:
        raise PendingFrame(f"尚未稳定识别{BALLS[ball]}。")
    if not target.inside:
        raise ValueError("请将目标球心放到画面标出的九宫格内。")
    return target


def single_target(scene, ball, *, now=None):
    """独立按钮只检查所选球。自动选序仍通过 visible 检查整幅画面。"""
    _fresh(scene, now, only=ball)
    return _target(scene, ball)


def visible(scene, ball, *, now=None, allow_contact=False):
    _fresh(scene, now)
    target = _target(scene, ball)
    for name, other in scene.balls.items():
        if name == ball or not needs_clearance(target, other):
            continue
        if not other.stable:
            raise PendingFrame(f"{BALLS[name]}的位置仍在变化。")
        minimum = (DIAMETER[ball] + DIAMETER[name])/2
        if allow_contact and other.inside:
            minimum -= PLANNED_OVERLAP_MM
        if not dist(other.table_xy, target.table_xy) > minimum:
            raise Blocked(f"与{BALLS[name]}过近，球心间距需大于 {minimum:g} mm。")
    return target


def _clearance(session, origin, start, balls, profiles, skip, *, from_z=None, via=()):
    """单独点击回位时，核对当前位置到放球点的完整路线。"""
    t = session.result
    offset = np.array(t["tcp_to_center_tool_mm"])
    ref = (_rotation(t["reference_pose"][3:]) @ offset)[:2]
    reference_z = max(profile.z_mm for profile in profiles.values())
    obstacles = []
    for key, other in balls.items():
        center = np.array(other.arm_xy) + ref
        if not np.isfinite(center).all():
            raise ValueError(f"{BALLS[key]}位置无效。")
        if not other.stable:
            raise PendingFrame(f"{BALLS[key]}位置尚未稳定。")
        gap = HAND_RADIUS + DIAMETER[key]/2 + GAP
        floor = reference_z + DIAMETER[key] + AIR_GAP
        if (key != skip and dist(center,origin[:2]) < gap + np.linalg.norm(offset)
                or from_z is not None and dist(center,start[:2]) < gap + np.linalg.norm(offset)
                and from_z < floor):
            raise ValueError(f"{BALLS[key]}靠近升降或转腕路径，请先移开。")
        obstacles.append((key,center,gap,floor))
    if not obstacles:
        return
    points = (start,*via,origin)
    for a,b in zip(points,points[1:]):
        for left,right,z0,z1,error in _sweep(a,b,offset):
            for key,center,gap,floor in obstacles:
                interval = _overlap(left,right,center,gap+error)
                if interval and min(z0+u*(z1-z0) for u in interval) < floor-1e-8:
                    raise Blocked(f"{BALLS[key]}挡住横移路径，无法保持足够间隙。")


@dataclass(frozen=True)
class Plan:
    hover: tuple
    pick: tuple
    home: tuple
    via: tuple = ()
    back: tuple = ()
    shift_mm: float = 0.
    geometry: GraspSpace | None = field(default=None, compare=False, repr=False)
    travel_ratio: float | None = None
    height_adjust_mm: float = 0.

    def outbound(self):
        return (*self.via, self.hover)

    def inbound(self):
        return self.back or (*reversed(self.outbound()), self.home)

    def points(self):
        return (*self.outbound(), self.pick, *self.inbound())


def confirmed_over_limit(transform):
    """超限记录必须已在联合标定程序中明确确认，抓球程序不代为确认。"""
    if not over_error_limit(transform):
        return False
    if transform.get("error_confirmed") is not True:
        raise ValueError("联合标定误差超限，尚未确认采用，请先重新标定或在联合标定程序中确认。")
    return True


def pick_xy(session, target, name, offsets=DEFAULTS):
    # 九宫格从左列到右列的方向。位移只用联合标定的旋转部分，不叠加平移。
    t = session.result
    if not t or t.get("model") != "three_finger_center" or t["offset_rank"] != 3:
        raise ValueError("需要通过验证、可补偿手腕姿态的三指中心标定。")
    tl, tr, bl, br = np.asarray(session.table()[1:], dtype=float)
    right = np.asarray(t["matrix_mm"], dtype=float)[:2,:2] @ ((tr-tl) + (br-bl))
    length = np.linalg.norm(right)
    if not isfinite(length) or length == 0:
        raise ValueError("无法确定九宫格向右方向。")
    return np.asarray(target.arm_xy) + offsets[name].right(target.cell) * right / length


def plan_for(session, home, profiles, name, target, *, yaw=None, offsets=DEFAULTS):
    return _plan_at(session, home, profiles, name, pick_xy(session, target, name, offsets), yaw, offsets)



def _plan_at(session, home, profiles, name, grasp_xy, yaw, offsets, *, height_adjust_mm=0.):
    t = session.result
    confirmed_over_limit(t)
    if frame(t) != frame(home) or any(
            (v.current_tool_id, v.current_user_id) != frame(t) for v in profiles.values()):
        raise ValueError("初始点、球和联合标定的工具或坐标系不一致。")
    origin = tuple(home["actual_position"])
    if yaw is None:
        yaw = (origin[5]+90+180) % 360 - 180
    offset = np.array(t["tcp_to_center_tool_mm"])
    center = grasp_xy + (_rotation(t["reference_pose"][3:]) @ offset)[:2]
    drop = np.array(origin[:2]) + (_rotation(origin[3:]) @ offset)[:2]
    if not np.isfinite([center, drop]).all() or dist(center, drop) <= 100:
        raise Blocked("目标与初始放球点的水平间距未超过 10 厘米。")
    _check_heights(profiles, offsets)
    z = pick_z(profiles, name, offsets) + height_adjust_mm
    return _pose_plan(origin, profiles[name].z_mm, DIAMETER[name], center, offset, z, (180., 0., yaw))


def _pose_plan(origin, recorded, diameter, center, offset, z, rpy):
    # 以原竖直抓取姿态下的三指中心为固定点，同时补偿改变姿态引起的 XYZ 位移。
    r = _rotation(rpy)
    dx,dy,dz = r @ offset
    height = z if rpy[:2] == (180.,0.) else float(z - offset[2] - dz)
    pick = (float(center[0]-dx), float(center[1]-dy), height, *rpy)
    floor = z + diameter
    safe = floor + TRAVEL_RESERVE
    hover_z = max(recorded+diameter, safe, height+diameter+TRAVEL_RESERVE)
    # 低初始位只允许先原地升高，返回时在同一 XY 恢复原高度。
    via = (elevated(origin,safe),) if origin[2] < safe else ()
    return Plan(elevated(pick,hover_z),pick,origin,via)


def _levels(top, bottom):
    """从候选高度向下逐档搜索，包含最低允许高度。"""
    while top > bottom:
        yield top
        top -= Z_STEP
    yield bottom


def _check_drop(session,home,balls,name):
    """放球点要空出。旁球的投影半径不作为悬停高度的下限。"""
    t = session.result
    offset = np.array(t["tcp_to_center_tool_mm"])
    ref = (_rotation(t["reference_pose"][3:])@offset)[:2]
    pose = home["actual_position"]
    palm = np.array(pose[:2])+(_rotation(pose[3:])@offset)[:2]
    for key,other in balls.items():
        if key != name and dist(np.array(other.arm_xy)+ref,palm) <= HAND_RADIUS+DIAMETER[key]/2+GAP:
            raise Blocked(f"{BALLS[key]}占用放球点，请先移开。")


def _midpoint(start, end, z, yaw):
    return ((start[0]+end[0])/2, (start[1]+end[1])/2, z, 180., 0., yaw)


def _screen(arm,start,end):
    # 在完整逐点预检前，先筛掉途中会达到限位的方向。使用相同的相对轴角插值。
    samples = tuple(_segments(start,end,minimum=4))
    return all(arm.can_reach(samples[round(len(samples)*t)-1]) for t in (.75,.5,.25))



def _reverse_paths(plan,space):
    """反向转腕只在高处进行，去回程经过相同的停点，避免直返又选回短弧。"""
    if space.limit is None:
        return
    start = plan.via[-1] if plan.via else plan.home
    end = plan.hover
    height = max(start[2],end[2])
    for attitudes in split_turns(start,end):
        via = []
        for i,rpy in enumerate(attitudes,1):
            t = i/(len(attitudes)+1)
            xy = tuple(x+t*(y-x) for x,y in zip(start[:2],end[:2]))
            via.append((*xy,height,*rpy))
        if space.travel_clear((start,*via,end)) and space.travel_clear((end,*reversed(via),start)):
            outbound = (*plan.via,*via)
            yield replace(plan,via=outbound,back=(end,*reversed(outbound),plan.home))


def _separate_turn(plan, space):
    """大角度转腕时，在初始位上方调到横移高度，原地转完停稳再平移。"""
    start = plan.via[-1] if plan.via else plan.home
    end = plan.hover
    mm, angle = _error(start,end)
    if (not mm or start[:2] == end[:2] or angle >= HALF_TURN_DEG
            or angle/FEEDBACK_DEG <= mm/FEEDBACK_MM):
        return
    level = elevated(start,end[2])
    turned = (*level[:3],*end[3:])
    via = (level,turned) if level != start else (turned,)
    points = (start,*via,end)
    if space.travel_clear(points) and space.travel_clear(points[::-1]):
        outbound = (*plan.via,*via)
        yield replace(plan,via=outbound,back=(end,*reversed(outbound),plan.home),
                      travel_ratio=mm/angle)


def _turning_paths(plan, space):
    """沿短弧在高处提前转腕。"""
    start = plan.via[-1] if plan.via else plan.home
    end = plan.hover
    xy = tuple((x+y)/2 for x,y in zip(start[:2],end[:2]))
    high = max(start[2],end[2])
    try:
        rotations = tuple(_segments(start,end,minimum=8))
    except Unreachable:
        # 单段没有唯一转向时，仍可用两个各自方向明确的分段。
        return
    for fraction in (.75,.9):
        rpy = rotations[round(len(rotations)*fraction)-1][3:]
        for height in dict.fromkeys(((start[2]+end[2])/2,high,high+10.,high+20.,high+30.,high+40.)):
            via = (*xy,height,*rpy)
            if space.travel_clear((start,via,end)):
                yield replace(plan,via=(*plan.via,via))
                break


def _early_turn(plan):
    # 低处先原位升高，再在前半段完成转腕；进入下降段前姿态已经固定。
    start = plan.via[-1] if plan.via else plan.home
    middle = tuple((x+y)/2 for x,y in zip(start[:3],plan.hover[:3])) + plan.hover[3:]
    return Plan(plan.hover,plan.pick,plan.home,(*plan.via,middle))


def _returns(plan, raised, speed):
    """先抬至横移高度，再比较直达、升高后直达和经过转腕点的回程。"""
    if plan.back:
        yield plan.back
        return
    # 低放球位必须先回到正上方，再原地下降。该点即使直达也不能删除。
    end = (raised, plan.home) if raised != plan.home else (plan.home,)
    original = plan.inbound()
    if original == (plan.hover, *end):
        yield original
        return

    choices = [(plan.hover, *end), original]
    if plan.hover[3:] == plan.pick[3:]:
        # 同一竖直线可以多提一些，躲开同步转腕时下探的指尖。回正段不外推。
        choices.append((elevated(plan.hover,plan.hover[2]+Z_STEP), *end))

    def duration(route):
        return sum(segment_seconds(a,b,speed) for a,b in zip((plan.pick,*route),route))

    yield from sorted(choices, key=duration)


def plan_route(arm, session, home, profiles, name, target, scene=None, *,
               speed=MotionSpeed(), return_speed=None, offsets=DEFAULTS, incremental=False,
               allow_contact=False):
    """手动一次求解，自动交替推进各球。只有整条往返预检通过后才产出计划。"""
    if arm is None:
        raise ValueError("执行路线必须由机械臂完成预检。")
    steps = _route_steps(arm,session,home,profiles,name,target,scene,
                         speed=speed,return_speed=return_speed,offsets=offsets,allow_contact=allow_contact)
    if incremental:
        return steps
    return next(plan for plan in steps if plan is not None)


class _SearchComplete(Exception):
    """本组候选的点位筛查已完成。"""


class _RouteChecks:
    """限制每个目标的筛选量。整条路线的六轴检查不降采样、不截断。"""
    MAX_PROBES = 192 + 32*12

    def __init__(self, arm):
        self.arm = arm
        self.known = {}
        self.remaining = 0
        self.paths = 0

    def can_reach(self, point):
        if point not in self.known:
            # 中心和微调共享原有总量，避免在新高度上重复耗尽整套筛查。
            if self.remaining == 0 or len(self.known) >= self.MAX_PROBES:
                raise _SearchComplete
            self.remaining -= 1
            self.known[point] = self.arm.can_reach(point)
        return self.known[point]

    def preflight(self, points, *, home_end):
        if self.paths >= 6:
            raise _SearchComplete
        self.paths += 1
        self.arm.preflight(points,home_end=home_end)


def _route_steps(arm, session, home, profiles, name, target, scene=None, *,
                 speed, return_speed, offsets, allow_contact=False):
    """先查原高度，再查同一水平位置的斜抓，最后才检查水平微调。"""
    grasp_xy = pick_xy(session,target,name,offsets)
    preview = _plan_at(session,home,profiles,name,grasp_xy,None,offsets)
    balls = scene.balls if scene is not None else {}
    _check_drop(session,home,balls,name)
    space = GraspSpace(session,name,target,balls,grasp_xy,preview.pick[2],offsets,
                       allow_contact=allow_contact)
    def check_start(candidate, area):
        raised = candidate.via[-1] if candidate.via else candidate.home
        if not area.travel_clear((raised,),lift_from=candidate.home):
            raise Blocked("初始位或原地升降时，手指与台面或球的间隙不足。")
        if candidate.via and not arm.can_reach(raised):
            raise Unreachable("初始位无法原地抬高到横移下限。")

    check_start(preview,space)
    checks = _RouteChecks(arm)
    def search(xy, candidate, area, shift, *, end_tilt=None):
        checks.remaining = checks.MAX_PROBES if end_tilt is not None else (12 if shift else 192)
        try:
            yield from _center_steps(checks,session,profiles,name,target,xy,candidate,area,
                                     speed,return_speed,shift,end_tilt=end_tilt)
        except _SearchComplete:
            raise Unreachable(f"第 {target.cell} 格{BALLS[name]}在限定候选内未找到安全的往返路线。") from None

    try:
        yield from search(grasp_xy,preview,space,0.)
        return
    except Unreachable as exc:
        # 只扩展工作空间不够的情况，台面、指缝等明确的安全拒绝直接上报。
        failure = exc

    budget = CENTER_TOLERANCE_MM - center_feedback_mm(session)
    # 只上调手的中心。按新高度重算整条路径和起点净空，不叠加水平微调。
    for end,up in space.tilt_adjustments(budget):
        if checks.paths >= 6 or len(checks.known) >= checks.MAX_PROBES:
            break
        yield None
        try:
            candidate = _plan_at(session,home,profiles,name,grasp_xy,None,offsets,height_adjust_mm=up)
            area = GraspSpace(session,name,target,balls,grasp_xy,candidate.pick[2],offsets,
                              allow_contact=allow_contact)
            check_start(candidate,area)
            for plan in search(grasp_xy,candidate,area,0.,end_tilt=end):
                yield None if plan is None else replace(plan,height_adjust_mm=up)
            return
        except (Blocked, Unreachable):
            continue

    # 每毫米一圈并包含可用边界，留出浮点舍入量，不透支到位反馈预算。
    radius = budget - 1.e-9
    if radius > 0. and checks.paths < 6:
        for step in range(1,int(radius)+2):
            distance = min(float(step),radius)
            for direction in range(0,360,45):
                if checks.paths >= 6 or len(checks.known) >= checks.MAX_PROBES:
                    raise failure
                yield None
                angle = radians(direction)
                xy = grasp_xy + distance*np.array((cos(angle),sin(angle)))
                try:
                    candidate = _plan_at(session,home,profiles,name,xy,None,offsets)
                    area = GraspSpace(session,name,target,balls,xy,candidate.pick[2],offsets,
                                      allow_contact=allow_contact)
                    shift = dist(space.center,area.center)
                    if not 0. < shift <= budget:
                        continue
                    yield from search(xy,candidate,area,shift)
                    return
                except (Blocked, Unreachable):
                    continue
    raise failure


def _center_steps(arm,session,profiles,name,target,grasp_xy,preview,space,
                  speed,return_speed,shift_mm,*,end_tilt=None):
    """各中心独立核对净空、抓取点、悬停点和整条往返路径。"""
    can_reach = arm.can_reach

    ref = session.result["reference_pose"][5]
    origin = preview.home
    raised = preview.via[-1] if preview.via else origin
    back = return_speed if return_speed is not None else speed
    diameter = DIAMETER[name]
    recorded = profiles[name].z_mm
    # 单独计算去回程的同步转腕余量。去程的时间从完成必要的原地抬升后算起。
    preferred = preview.hover[2]
    length = dist(raised[:3], (*grasp_xy,preferred))
    dz = preferred-raised[2]
    times = ((length/speed.linear,speed.wrist),
             (max(dist(raised[:2],grasp_xy)/back.linear,abs(dz)/(back.up if dz <= 0 else back.down)),back.wrist))

    def orientations(tilt):
        # 以水平轴的方向区分倾斜方位，绕工具轴的转动仍独立搜索。
        options = []
        # 水平微调只扩展一组离散姿态，不把完整的原中心高度和角度网格乘上偏移点数。
        yaw_step = 45 if shift_mm else 5
        for direction in (range(0,360,45) if tilt else (0,)):
            for delta in range(-180+yaw_step,181,yaw_step):
                yaw = (origin[5]+delta+180)%360-180
                rpy = inclined_rpy(yaw,tilt,direction)
                gap = space.clearance(_rotation(rpy))
                if gap <= 0:
                    continue
                diff = abs((yaw-ref+180)%360-180)
                cost = sum(max(0.,abs(delta)/wrist-seconds) for seconds,wrist in times)
                options.append(((-gap,cost,diff,abs(delta)),rpy))
        return sorted(options,key=lambda v:v[0])

    def representatives(options):
        # 每个方向区间优先取指缝最大的朝向，保留原时间排序的首选。
        # 低位大倾角起点还要给手腕留下转向余量，不能只试最接近初始位的一小段。
        if not options:
            return []
        chosen = [options[0]] if space.contact_indices else []
        if pick_tilt_deg(origin[3:]) > MAX_PICK_TILT:
            for turn in (90.,120.,150.,180.,60.):
                chosen.append(min(options,key=lambda item:abs((item[1][2]-origin[5]-turn+180)%360-180)))
        chosen.append(options[0])
        bins = {}
        for item in options:
            bins.setdefault(round(((item[1][2]-origin[5])%360)/30.)%12,item)
        chosen.extend(bins.values())
        chosen.append(min(options,key=lambda item:abs((item[1][2]-origin[5]+180)%360-180)))
        return list(dict.fromkeys(chosen))

    def pose(rpy):
        return _pose_plan(origin,recorded,diameter,space.center,space.offset,space.z,rpy)

    def flat_paths(options):
        # 由球径、指尖和邻球净空直接算最低高度，不逐个查询每个 5 mm 高度。
        for _,rpy in options:
            yield None
            plan = pose(rpy)
            if plan.pick[2] <= 0 or not can_reach(plan.pick):
                continue
            rise = space.approach_rise(sin(radians(pick_tilt_deg(rpy))))
            h = max(plan.hover[2],plan.pick[2]+rise)
            candidate = replace(plan,hover=elevated(plan.hover,h))
            yield candidate
            # 邻球可能只挡住中途。直接给出能越过最高球的高度，不从低到高逐档试。
            over = max(space.z+d+TRAVEL_RESERVE+space.angle_error for _,d,_ in space.obstacles)
            higher = elevated(plan.hover,max(h+Z_STEP,over))
            if orientation_difference_deg(raised[3:],higher[3:]) < HALF_TURN_DEG:
                if not space.travel_clear((raised,higher)):
                    higher = elevated(plan.hover,max(raised[2],h+diameter,higher[2]))
                yield replace(plan,hover=higher)
            if can_reach(candidate.hover):
                yield from _reverse_paths(candidate,space)
            if can_reach(higher):
                yield from _reverse_paths(replace(plan,hover=higher),space)
            if not shift_mm and can_reach(candidate.hover):
                yield from _turning_paths(candidate,space)
                yield _early_turn(candidate)

    def headings_for_pick(options, ends):
        # 上调后先筛低位。每个绕腕方向独立检查一圈倾斜方位，再从可达点向上搜索。
        directions = (270,0,90,180,315,225,45,135)
        if end_tilt is not None:
            # 细查 30° 绕腕、15° 倾斜方向的组合，保留原有 45° 网格中的其余方向。
            for delta in sorted(set(range(0,360,30)) | set(range(0,360,45))):
                yaw = (ref+delta+180)%360-180
                gap = space.clearance(_rotation((180.,0.,yaw)))
                if gap <= 0.:
                    continue
                reachable = []
                for direction in (range(0,360,15) if delta%30 == 0 else directions):
                    yield None
                    last = inclined_rpy(yaw,end_tilt,direction)
                    if space.clearance(_rotation(last)) > 0. and can_reach(pose(last).pick):
                        reachable.append(direction)
                if reachable:
                    yield yaw,gap,reachable
            return
        choices = [(unit[2],-rank[0]) for rank,unit in options]
        # 正抓全部不可达时，按标定姿态补查台面坐标系下的固定方向。
        if ends and not any(can_reach(pose(unit).pick) for _,unit in options):
            fixed = []
            for delta in range(0,360,45):
                yaw = (ref+delta+180)%360-180
                gap = space.clearance(_rotation((180.,0.,yaw)))
                if gap > 0.:
                    fixed.append((yaw,gap))
            choices = list(dict.fromkeys(fixed+choices))
        for yaw,gap in choices:
            yield yaw,gap,directions

    def incline(options):
        if space.table is None:
            return
        ends = space.pick_angles() if end_tilt is None else (end_tilt,)
        for item in headings_for_pick(options,ends):
            yield None
            if item is None:
                continue
            yaw,gap,headings = item
            upright = pose((180.,0.,yaw))
            vertical = end_tilt is None and can_reach(upright.pick)
            for angle in range(1,int(MAX_PICK_TILT)+1):
                angles = tuple(end for end in ends if end < angle)
                if vertical:
                    angles = (*angles,0.) if space.big else (0.,*angles)
                elif end_tilt is None and space.allowed_tilt(angle):
                    # 同方向也查全程保持该倾角的路线，避免变角搜索用完点位预算。
                    angles = (*angles,angle)
                if not angles:
                    continue
                rise = space.approach_rise(sin(radians(angle)))
                for direction in headings:
                    yield None
                    high = pose(inclined_rpy(yaw,angle,direction))
                    z = max(high.hover[2],high.pick[2]+rise)
                    hover = elevated(high.hover,z)
                    if not space.travel_clear((hover,hover)):
                        continue
                    for end in angles:
                        # 恒定姿态沿竖直线升降，最低点的手指净空覆盖整段。
                        if end < angle and not space.straightening_clear(gap,angle,z-high.pick[2],end):
                            continue
                        last = inclined_rpy(yaw,end,direction)
                        if end and space.clearance(_rotation(last)) <= 0:
                            continue
                        pick = pose(last).pick if end else upright.pick
                        if pick[2] <= 0 or not can_reach(pick):
                            continue
                        if not can_reach(hover):
                            break
                        candidate = Plan(hover,pick,origin,preview.via)
                        yield from _separate_turn(candidate,space)
                        yield candidate
                        yield from _reverse_paths(candidate,space)
                        yield from _turning_paths(candidate,space)

    def candidates():
        nonlocal clear
        upright = representatives(orientations(0))
        clear = bool(upright)
        if end_tilt is not None:
            yield from incline(upright)
            return
        yield from flat_paths(upright)
        if not shift_mm:
            yield from incline(upright)
        for tilt in range(1,int(MAX_PICK_TILT)+1):
            if not space.allowed_tilt(tilt):
                break
            options = representatives(orientations(tilt))
            clear = clear or bool(options)
            yield from flat_paths(options[:6])

    failure = None
    clear = False
    for plan in candidates():
        # 每个球可在候选之间让出控制权，整条路线的预检始终连续执行。
        yield None
        if plan is None:
            continue
        try:
            # 升高的起点已检查，低处原地升降不计作横移。
            points = (raised,*plan.via[len(preview.via):],plan.hover)
            if not can_reach(plan.hover) or not space.travel_clear(points):
                continue
            if not all(can_reach(q) for q in points[1:-1]):
                continue
            if not all(_screen(arm,a,b) for a,b in zip(points,points[1:])):
                continue
        except Unreachable as exc:
            failure = exc
            continue
        for route in _returns(plan,raised,back):
            yield None
            try:
                if route != plan.inbound():
                    lift = route[0]
                    if not space.travel_clear((lift,raised)):
                        continue
                    if lift != plan.hover and not can_reach(lift):
                        continue
                    if not _screen(arm,lift,raised):
                        continue
                selected = replace(plan,back=route,shift_mm=shift_mm,geometry=space)
                # 按用时逐一预检，执行和自动计时共用通过的整条路线。
                arm.preflight(selected.points(),home_end=True)
                yield selected
                return
            except Unreachable as exc:
                failure = exc
    if failure:
        raise failure
    if not clear:
        why = "请核实单指安装角。" if not space.fingers else "未找到足够的指缝间隙。"
        raise Blocked(f"第 {target.cell} 格{BALLS[name]}的手指可能碰到邻球，{why}")
    why = "指尖基准 Z 未填，未启用倾斜。" if space.table is None else ""
    raise Unreachable(f"第 {target.cell} 格{BALLS[name]}未找到满足横移高度、邻球间隙和六轴限位的往返路径。{why}")


class UnconfirmedReturn(str):
    """收紧结果未确认，保持原手势回位并松手后，界面单独提示。"""


class Task:
    def __init__(self, root, home, session, profiles, speeds, stop, report, camera,
                 *, connection=None, lock_view=None, offsets=DEFAULTS, log=None, standby=None):
        self.root, self.home, self.session, self.profiles = root, home, session, profiles
        self.outbound_speed, self.return_speed, self.grip_speed = speeds
        self.stop, self.report, self.camera = stop, report, camera
        self.lock_view = lock_view
        self.connection = connection
        self.offsets = offsets
        self.log = log
        self.standby = standby
        self._departure_target = None

    def _verify_connection(self, arm):
        # 即使已预连接仍读实时模式。重建连接时必须先重新设置断网保护。
        if self.standby is not None and not arm.watchdog_ready:
            self._step("重建连接后设置断网停止保护")
            arm.prepare_standby()
        else:
            arm.check_mode()

    def _step(self, name, note=""):
        if self.log is not None:
            self.log.step(name, note)

    def _run(self, action, *args):
        if self.log is None:
            return action(*args)
        if self.standby is not None:
            self.log.preparation(self.standby.rows())
        self.log.start()
        try:
            result = action(*args)
        except Exception as exc:
            status = "已停止" if isinstance(exc, InterruptedError) else "中止"
            self.log.finish(status, str(exc))
            raise
        status = "未确认抓稳" if isinstance(result, UnconfirmedReturn) else "完成"
        self.log.finish(status, str(result))
        return result

    def _move(self, arm, pose, name, *, outbound=False):
        # 不额外查询控制器。记录这次下发的目标和从调用到返回的时间。
        self._step(name, "目标 XYZ (mm)  %.3f / %.3f / %.3f    姿态 (°)  %.2f / %.2f / %.2f" % tuple(pose))
        if self.log is not None:
            arm.timing = self.log.motion
        arm.move(pose, outbound=outbound)

    def _guard_segment(self, arm, name, plan, **limits):
        table = tip_limit(name,self.offsets)
        if plan.travel_ratio is not None and limits.get("floor_mm") is not None:
            limits.update(travel_ratio=plan.travel_ratio)
        if table is not None:
            limits.update(tip_floor=table, center_offset=self.session.result["tcp_to_center_tool_mm"],
                          hand_radius=HAND_RADIUS)
        arm.guard_pick_segment(geometry=plan.geometry, **limits)

    def check(self):
        if self.stop.is_set():
            raise InterruptedError("已请求停止。")
        if self.home != load_home(self.root):
            raise ValueError("初始位置已变更，请重新读取。")
        self.session.check()
        if self.profiles != load_profiles(self.root):
            raise ValueError("球的记录已更新，请重新读取。")

    def inspect(self, check_frame, *, since=None):
        # 停稳时才允许等相机重新积累稳定帧。真实移位、同格冲突和保护报警立即上报。
        end = monotonic() + FRAME_WAIT
        for attempt in range(1 + int(FRAME_WAIT/.02)):
            if self.stop.is_set():
                raise InterruptedError("已请求停止。")
            live = self.camera()
            try:
                if since is not None and (live is None or live.at < since):
                    raise PendingFrame("通信恢复后相机没有更新。")
                return check_frame(live)
            except PendingFrame as exc:
                if attempt == 0:
                    self.report(f"等待画面稳定    {exc}")
                    if self.log is not None:
                        self.log.event("等待画面稳定", str(exc))
                if monotonic() >= end or attempt == int(FRAME_WAIT/.02):
                    raise ValueError(f"画面未能及时恢复。{exc}") from exc
                if self.stop.wait(.02):
                    raise InterruptedError("已请求停止。")

    def home_only(self):
        return self._run(self._home_only)

    def _home_only(self):
        self._step("检查标定与初始位")
        self.check()
        self.report("正在检查回位路径和六个关节角")
        self._step("连接机械臂")
        with Arm(self.home, self.stop, speed=self.return_speed, connection=self.connection,
                 returning=True) as arm:
            self._step("核对当前位置")
            state = arm.origin()
            current = state["actual_position"]
            if frame(state) != frame(self.home):
                raise ValueError("当前坐标系或工具与初始记录不符。")
            if at_home(state, self.home):
                self._step("结束会话", "已经在初始位置")
                return "已在初始位置，六个关节角一致。"
            self._verify_connection(arm)
            def check_return(live,path):
                _fresh(live)
                _clearance(self.session, path[-1], current, live.balls, self.profiles,
                           None, from_z=current[2],via=path[:-1])

            def verify_path(path):
                # 逆解可能耗时超过一帧的有效期。每条候选路线都用停稳时的新画面。
                self.inspect(lambda live: check_return(live,path))

            self._step("规划回位路径")
            path = _return_route(arm, state, self.home, self.profiles,verify_path)
            verify_path(path)
            for i, pose in enumerate(path, 1):
                self._step("回位前复核")
                self.check()
                self.report(f"回到初始位置    {i} / {len(path)}    保持三指开合")
                self._move(arm, pose, "回位移动")
            self._step("核对回位")
            if not at_home(arm.read(), self.home):
                raise RuntimeError("未能核实初始姿态。")
            self._step("结束会话")
        return "已回到初始位置，六个关节角一致。"

    def _return_from_pick(self, arm, hand, plan, tag, *, name, floor, missed):
        # 未确认抓稳时先核实仍在原抓取点，不对故障、取消或未知停点启动回位。
        self._step("准备回程", tag)
        self.inspect(_camera_ready)
        if missed:
            self.check()
            state = arm.read()
            mm, deg = _error(state["actual_position"], plan.pick)
            if frame(state) != frame(self.home) or not (mm <= FEEDBACK_MM and deg <= FEEDBACK_DEG):
                raise RuntimeError("没有停在抓取点，未松手或自动撤回。")
            arm.check_mode()

        # 执行出发前已经逐段核准的回程，保持当前会话和持球检查。
        arm.set_speed(self.return_speed)
        for i,pose in enumerate(plan.inbound()):
            self._step("回程前复核")
            self.check()
            hand.check_hold()
            arm.wait_hand()
            if i == 0:
                self._guard_segment(arm,name,plan,vertical=True,arrival_floor=floor)
                title = "保持手指，垂直抬起" if missed else "垂直提起"
            else:
                self.inspect(_camera_ready)
                if pose == plan.home and pose[2] < floor + TRAVEL_RESERVE:
                    self._guard_segment(arm,name,plan)
                    title = "已回到放球点上方，原地恢复初始高度"
                else:
                    self._guard_segment(arm,name,plan,floor_mm=floor)
                    title = "按预检路线返回，同步恢复初始高度和姿态"
            self.report(f"{tag}   {title}")
            self._move(arm, pose, "垂直抬起" if i == 0 else "回程移动")
        self._step("核对回位与持球状态")
        self.check()
        hand.check_hold()
        if not at_home(arm.read(), self.home):
            raise RuntimeError("回位核对失败，未松手。")
        self.check()
        self.report("回位已核实，直接松手")
        self._step("松手")
        self._release(arm, hand)
        self._step("松手后同步")
        arm.wait_hand()
        self._step("松手完成")

    def _release(self, arm, hand):
        hand.release()

    def _execute_pick(self, arm, hand, plan, name, target, tag):
        """手动、自动共用同一组已预检的运动和抓放指令。"""
        base_z = pick_z(self.profiles,name,self.offsets)
        floor = base_z + plan.height_adjust_mm + DIAMETER[name]
        high, low = (pick_tilt_deg(pose[3:]) for pose in (plan.hover,plan.pick))
        note = (f"横移最低 Z {floor:.3f} mm，悬停 Z {plan.hover[2]:.3f} mm，"
                f"悬停倾角 {high:.1f}°，抓取倾角 {low:.1f}°，水平微调 {plan.shift_mm:.3f} mm")
        if plan.height_adjust_mm:
            note += f"，三指中心上调 {plan.height_adjust_mm:.3f} mm"
        if self.log is not None:
            self.log.event("抓取姿态",note)
            back = plan.inbound()
            stages = len(back)-1-int(plan.home[2] < floor+TRAVEL_RESERVE)
            self.log.event("回程规划",f"提起至 Z {back[0][2]:.3f} mm，横移 {stages} 段")
        for i,pose in enumerate(plan.outbound()):
            self.check()
            lifting = i == 0 and plan.home[2] < floor + TRAVEL_RESERVE
            if lifting:
                if pose[:2]+pose[3:] != plan.home[:2]+plan.home[3:]:
                    raise RuntimeError("初始位低，须先保持姿态原地升高。")
                self._guard_segment(arm,name,plan,arrival_floor=floor)
                self.report(f"{tag}   先原地升高到横移高度")
            else:
                self._guard_segment(arm,name,plan,floor_mm=floor)
                self.report(f"{tag}   前往{BALLS[name]}上方，{note}")
            previous = plan.home if i == 0 else plan.via[i-1]
            level = (pose[:2] == previous[:2] and pose[3:] == previous[3:])
            self._move(arm, pose, "原地升高" if lifting else "去程移动", outbound=not level)
            self._step("去程复核" if pose != plan.hover else "下降前复核")
        arm.wait_hand()
        self.check()
        try:
            self.inspect(_camera_ready)
        except ValueError as exc:
            raise ValueError(f"未下降。{exc}") from exc
        self.check()
        self.report(f"第 {target.cell} 格   下降至 Z {plan.pick[2]:.3f} mm，抓取倾角 {low:.1f}°")
        self._guard_segment(arm,name,plan,vertical=True)
        self._move(arm, plan.pick, "垂直下降")
        self._step("收紧前检查")
        self.check()
        self.report(f"{BALLS[name]}收紧中，先受阻的手指保持，其余继续收紧，等待三指分别确认")
        current = arm.read()["actual_position"]
        table = tip_limit(name,self.offsets)
        if table is not None:
            check_tip_floor(current,table,self.session.result["tcp_to_center_tool_mm"],HAND_RADIUS)
        if pick_tilt_deg(current[3:]) > MAX_PICK_TILT + 1.e-12:
            raise RuntimeError("收紧前末端倾角超过允许范围。")
        # 用出发前最后确认的球位和当前位置核对三指中心，保留用户设定的格子修正。
        latest = self._departure_target if self._departure_target is not None else target
        t = self.session.result
        offset = np.asarray(t["tcp_to_center_tool_mm"])
        wanted = pick_xy(self.session,latest,name,self.offsets) + (_rotation(t["reference_pose"][3:]) @ offset)[:2]
        measured = np.asarray(current[:3]) + _rotation(current[3:]) @ offset
        if plan.height_adjust_mm:
            error = dist(measured,(*wanted,base_z-offset[2]))
            axis = "三维"
        else:
            error = dist(measured[:2],wanted)
            axis = "水平"
        if not isfinite(error) or error > CENTER_TOLERANCE_MM + 1.e-9:
            raise RuntimeError(f"收紧前三指中心{axis}偏差 {error:.3f} mm 超限。")
        if self.log is not None:
            self.log.event("三指中心复核", f"{axis}偏差 {error:.3f} mm")
        self.check()
        self._step("收紧三指", f"手指跟随偏差上限 {self.offsets[name].close_max_lead:g}°")
        result = hand.grip()
        # 只接受灵巧手已转入保持状态的明确结果，绝不靠错误文本判断能否撤回。
        # 先记入本球的步骤，即使之后的复核或回程失败也能保留最初的原因。
        reason = result.get("reason") if isinstance(result, dict) and result.get("missed") is True else None
        self._step("收紧后复核", reason if isinstance(reason, str) else "")
        self.check()
        arm.wait_hand()
        if not isinstance(result, dict) or "missed" in result:
            if not isinstance(reason, str) or not reason.strip():
                raise RuntimeError("抓取结果不明确，未自动撤回。")
            tag = f"{BALLS[name]}未确认抓稳（{reason}）"
            self._return_from_pick(arm, hand, plan, tag, name=name, floor=floor, missed=True)
            return UnconfirmedReturn(f"{tag}，已按预检路线回到初始位置并松手。")
        if result.get("stable_fingers") != FINGERS:
            raise RuntimeError("三指收紧复核结果不完整，未自动撤回。")
        tag += "   三指受阻均已复核"
        if result.get("tightened"):
            pressed = "、".join(map(str, result["tightened"]))
            tag += f"   第 {pressed} 指压力确认，已追加 0.5° 指令"
        if result.get("current_stop"):
            fingers = "、".join(str(i) for i,v in enumerate(result["current_stop"], 1) if v)
            tag += f"   第 {fingers} 指已达设定电流，停止加力"
        if result["angle_mismatch"]:
            values = " / ".join(f"{v:g}°" for v in result["angles_deg"])
            tag += f"   三指实测 {values}，与标定有偏差"
        self._return_from_pick(arm, hand, plan, tag, name=name, floor=floor, missed=False)
        return f"{BALLS[name]}抓放指令完成，{tag}，已回初始位置。"

    def pick(self, name, selected):
        return self._run(self._pick, name, selected)

    def _pick(self, name, selected):
        self._step("检查标定与初始位")
        self.check()
        self._step("确认球位")
        scene, target = self.inspect(lambda live: (live, single_target(live, name)))
        if dist(target.table_xy, selected.table_xy) > MAX_DRIFT_MM or target.cell != selected.cell:
            raise ValueError("点击后球位变化，请重新选择。")
        self._step("计算抓取点", "球心 XY (mm)  %.3f / %.3f" % tuple(target.table_xy))
        plan_for(self.session, self.home, self.profiles, name, target, offsets=self.offsets)
        self.report(f"单抓第 {target.cell} 格{BALLS[name]}，不避让其他球")
        self._step("连接机械臂")
        with Arm(self.home, self.stop, speed=self.outbound_speed, connection=self.connection) as arm:
            self._step("核对初始姿态与模式")
            if not at_home(arm.read(), self.home):
                raise ValueError("请先点击「回到初始位置」，再选择抓球。")
            self._verify_connection(arm)
            self._step("规划抓取路径", "单抓，仅规划所选球，不避让其他球")
            plan = plan_route(arm, self.session, self.home, self.profiles, name, target,
                              speed=self.outbound_speed, return_speed=self.return_speed, offsets=self.offsets)
            tag = f"第 {target.cell} 格   悬停 Z {plan.hover[2]:.1f} mm"
            self._step("复核路线与球位", tag)
            self.check()
            self.report(f"{tag}   连接灵巧手，直接张开并确认到位")
            resumed_at = None
            locked = False

            def on_pause(reason):
                arm.pause_hand(reason)
                if self.log is not None:
                    self.log.event("通信暂停", reason)
                self.report(f"通信暂停   {reason}")

            def on_resume():
                nonlocal resumed_at
                resumed_at = monotonic()
                arm.resume_hand()
                if self.log is not None:
                    self.log.event("通信恢复")
                self.report("通信恢复   复核相机连接、标定和机械臂实际位置")

            def before_departure(live):
                ball = single_target(live, name)
                if dist(ball.table_xy, target.table_xy) >= MAX_DRIFT_MM or ball.cell != target.cell:
                    raise ValueError("球位已变化，未出发。")
                allowance = center_allowance_mm(plan,center_feedback_mm(self.session))
                if not dist(ball.table_xy,target.table_xy) <= allowance + 1.e-9:
                    raise ValueError("三指中心可能超出允许偏差，未出发。")
                self._departure_target = ball

            def verify_resume():
                # 由 Arm.wait_hand 在任务线程执行。前后均由 Arm 核对停点、关节及正解。
                self.check()
                self.inspect(_camera_ready if locked else before_departure, since=resumed_at)

            arm.verify_resume = verify_resume
            if monotonic()-scene.at > FRESH:
                self.inspect(before_departure)
            self._step("复核灵巧手预连接" if self.standby else "连接灵巧手")
            connect = self.standby.take if self.standby else Gripper
            hand = connect(self.profiles[name], self.stop, speed=self.grip_speed,
                           close_max_lead=self.offsets[name].close_max_lead,
                           on_pause=on_pause, on_resume=on_resume)
            if self.log is not None:
                hand.trace = self.log.hand_event
            try:
                with hand:
                    self._step("张开前检查")
                    arm.read()
                    self._step("张开三指")
                    hand.open()
                    self._step("出发前锁定球位")
                    arm.wait_hand()
                    self.check()
                    self.inspect(before_departure)
                    self.check()
                    locked = True
                    if self.lock_view is not None:
                        self.lock_view({name:self._departure_target})
                    return self._execute_pick(arm, hand, plan, name, target, tag)
            except InterruptedError as exc:
                if hand.error and not hand.error.startswith("已请求停止"):
                    raise RuntimeError(hand.error) from exc
                raise
