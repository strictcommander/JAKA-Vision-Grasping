"""用户点选后的一次抓放。收紧正常结束后保持末次指令，核实回位后才松手。"""
from dataclasses import dataclass
from datetime import datetime
import json
from math import ceil, dist, isfinite, radians, sqrt
from pathlib import Path
import re
from time import monotonic

import cv2
import numpy as np

from arm_motion import (MotionSpeed, FEEDBACK_MM, FEEDBACK_DEG, Arm, _Point, Unreachable,
                        _check_joints, _close, _error, _segments)
from ball_vision import DIAMETER, MAX_DRIFT_MM
from geometry import _rotation, orientation_difference_deg, over_error_limit
from grip_motion import FINGERS, Gripper, load_profiles
from heights import BALLS, CONTROLLER
from heights import _receive
from pick_offsets import DEFAULTS
from registration import write_new, stamp

# 三指展开外廓由 021S 的 coordinate4.urdf 和 STL 零姿态计算，
# 最远顶点距掌轴 106.22 mm，向上取整。预留量是本次试验的设置，不是精度保证。
HAND_RADIUS = 107
HAND_LENGTH = 193  # 三指模型沿掌轴的长度向上取整，单位 mm。
GAP = 20
AIR_GAP = 15
Z_STEP = 5.
FRESH = 0.8
FRAME_WAIT = 1.5
HOME_NAME = re.compile(r"初始位置_\d{8}_\d{6}_\d{6}\.json")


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
    # 仅调整抓取底点，不修改标定、悬停净空或初始位。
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


def _fresh(scene, now=None):
    _camera_ready(scene, now)
    if getattr(scene, "locked", False):
        raise PendingFrame("正在等待下一轮球位识别。")
    if scene.issues:
        raise ValueError(scene.issues[0])


def visible(scene, ball, *, now=None):
    _fresh(scene, now)
    target = scene.balls.get(ball)
    if not target or not target.stable:
        raise PendingFrame(f"尚未稳定识别{BALLS[ball]}。")
    if not target.inside:
        raise ValueError("请将目标球心放到画面标出的九宫格内。")
    for name, other in scene.balls.items():
        if name == ball:
            continue
        if not other.stable:
            raise PendingFrame(f"{BALLS[name]}的位置仍在变化。")
        minimum = (DIAMETER[ball] + DIAMETER[name])/2
        if dist(other.table_xy, target.table_xy) <= minimum:
            raise ValueError(f"与{BALLS[name]}过近，球心间距需大于 {minimum:g} mm。")
    return target


class Blocked(ValueError):
    """某一候选路径与邻球冲突，禁止该路径。"""


def _sweep(start, end, offset):
    """与机械臂相同的直线平移和相对轴角插值。下缘高度折算到竖直手腕的 TCP。"""
    first, last = np.array(start[:3]), np.array(end[:3])
    rotation = _rotation(start[3:])
    axis = cv2.Rodrigues(rotation.T @ _rotation(end[3:]))[0]
    angle = float(np.linalg.norm(axis))
    if angle >= np.pi-1e-8:
        raise Unreachable("两姿态相差 180°，转腕方向不唯一。")
    n = max(1,ceil(angle/radians(4.)))
    # 旋转点到转轴的距离不超过到工具点的距离。按二阶导数界补偿弦与弧的差。
    sag = (angle/n)**2 / 8
    radius = float(np.linalg.norm(offset))
    swing = float(np.linalg.norm((rotation @ axis)[:2]))/angle if angle else 0.
    ez = (radius + HAND_RADIUS + HAND_LENGTH)*sag*swing
    exy = (radius + HAND_LENGTH)*sag
    def edge(t):
        r = rotation @ cv2.Rodrigues(axis*t)[0]
        center = first + t*(last-first) + r @ offset
        tilt = float(np.linalg.norm(r[2,:2]))
        # 以三指中心为基准，将手指外缘因倾斜下降的距离也计入净空。
        low = center[2]+offset[2]-HAND_RADIUS*tilt+HAND_LENGTH*min(0.,-r[2,2])
        return center[:2],low-ez,HAND_LENGTH*tilt
    a,z0,w0 = edge(0.)
    for i in range(1,n+1):
        b,z1,w1 = edge(i/n)
        yield a,b,z0,z1,exy+max(w0,w1)
        a,z0,w0 = b,z1,w1


def _overlap(left,right,center,radius):
    """求整条弦落在保护圆里的参数区间，包含端点。"""
    delta = right-left
    length2 = float(delta @ delta)
    if not length2:
        return (0.,1.) if dist(center,left) <= radius else None
    u = float((center-left) @ delta / length2)
    perp2 = float(np.sum((center-left-u*delta)**2))
    if perp2 > radius**2:
        return None
    half = sqrt(max(0.,(radius**2-perp2)/length2))
    lo,hi = max(0.,u-half),min(1.,u+half)
    return (lo,hi) if lo <= hi else None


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

    def outbound(self):
        return (*self.via, self.hover)

    def inbound(self):
        return (*reversed(self.outbound()), self.home)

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


def _plan_at(session, home, profiles, name, grasp_xy, yaw, offsets):
    t = session.result
    confirmed_over_limit(t)
    if frame(t) != frame(home) or any(
            (v.current_tool_id, v.current_user_id) != frame(t) for v in profiles.values()):
        raise ValueError("初始点、球和联合标定的工具或坐标系不一致。")
    origin = tuple(home["actual_position"])
    # 重新计算每个绕竖轴角度下的工具点，三指中心始终对准同一目标。
    if yaw is None:
        yaw = (origin[5]+90+180) % 360 - 180
    rpy = (180., 0., yaw)
    ref = t["reference_pose"][3:]
    offset = np.array(t["tcp_to_center_tool_mm"])
    center_xy = grasp_xy + (_rotation(ref) @ offset)[:2]
    end_xy = np.array(origin[:2]) + (_rotation(origin[3:]) @ offset)[:2]
    if not np.isfinite([center_xy, end_xy]).all() or dist(center_xy, end_xy) <= 100:
        raise ValueError("目标与初始放球点的水平间距未超过 10 厘米。")
    xy = center_xy - (_rotation(rpy) @ offset)[:2]
    _check_heights(profiles, offsets)
    pick = (*map(float,xy), pick_z(profiles, name, offsets), *rpy)
    hover_z = max(profiles[name].z_mm, pick[2]) + DIAMETER[name]
    return Plan(elevated(pick,hover_z), pick, origin)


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


def _early_turn(plan):
    # 中途扶正时仍在向目标移动，不在初始点原地转腕。
    z = (plan.home[2]+plan.hover[2])/2
    middle = _midpoint(plan.home,plan.hover,z,plan.hover[5])
    return Plan(plan.hover,plan.pick,plan.home,(middle,))


def plan_route(arm, session, home, profiles, name, target, scene=None, *,
               speed=MotionSpeed(), return_speed=None, offsets=DEFAULTS):
    """按目标球位置、记录的抓深和六轴可达范围选择同步移动的往返路径。"""
    _check_heights(profiles, offsets)
    origin = home["actual_position"]
    grasp = max(profiles[name].z_mm, pick_z(profiles, name, offsets))
    bottom = grasp + GAP
    preferred = grasp + DIAMETER[name]
    if scene is not None:
        _check_drop(session,home,scene.balls,name)
    # 先考虑转腕与平移能同时完成的朝向，同等耗时优先靠近标定时的手腕角度。
    ref = session.result["reference_pose"][5]
    grasp_xy = pick_xy(session, target, name, offsets)
    distance = dist(origin[:2],grasp_xy)
    # 去程按空间直线长度估算，回程另受升降分量限制。两程分别计算同步转腕的耗时。
    back = return_speed if return_speed is not None else speed
    dz = preferred-origin[2]
    length = dist(origin[:3], (*grasp_xy, preferred))
    times = ((length / speed.linear, speed.wrist),
             (max(distance / back.linear, abs(dz) / (back.up if dz <= 0 else back.down)), back.wrist))
    def cost(delta):
        diff = abs((origin[5]+delta-ref+180)%360-180)
        return (sum(max(0.,abs(delta)/wrist-seconds) for seconds,wrist in times),diff)

    # 初始 Z 不参与截断。优先随接近目标下降，也试高于初始位的悬停点。
    upper = max(origin[2],preferred+DIAMETER[name])
    heights = (*_levels(preferred,bottom), *reversed(tuple(_levels(upper,preferred))[:-1]))
    reachable_pick = reachable_hover = False

    def candidates():
        nonlocal reachable_pick, reachable_hover
        # 先在每个朝向试最接近参考高度的直达段，再比较提前扶正的路径和其余高度。
        remaining = []
        for delta in sorted(range(-175,180,5),key=cost):
            yaw = (origin[5]+delta+180)%360-180
            base = _plan_at(session,home,profiles,name,grasp_xy,yaw,offsets)
            if not arm.can_reach(base.pick):
                continue
            reachable_pick = True
            levels = iter(heights)
            for z in levels:
                hover = elevated(base.pick,z)
                if arm.can_reach(hover):
                    reachable_hover = True
                    plan = Plan(hover,base.pick,base.home)
                    yield plan
                    remaining.append((plan,levels))
                    break
        for plan,_ in remaining:
            yield _early_turn(plan)
        for plan,levels in remaining:
            for z in levels:
                hover = elevated(plan.pick,z)
                if arm.can_reach(hover):
                    direct = Plan(hover,plan.pick,plan.home)
                    yield direct
                    yield _early_turn(direct)

    failure = None
    for plan in candidates():
        try:
            if plan.via and not arm.can_reach(plan.via[0]):
                continue
            if not all(_screen(arm,a,b) for a,b in zip((plan.home,*plan.via),plan.outbound())):
                continue
            arm.preflight(plan.points(),home_end=True)
        except Unreachable as exc:
            failure = exc
        else:
            return plan
    if failure:
        raise failure
    if not reachable_pick:
        raise Unreachable(f"第 {target.cell} 格{BALLS[name]}的竖直抓取点没有通过关节限位检查。")
    where = "移动途中" if reachable_hover else "竖直悬停点"
    raise Unreachable(f"第 {target.cell} 格{BALLS[name]}在{where}未找到满足六轴限位的路线。")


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

    def _return_from_pick(self, arm, hand, plan, tag, *, missed):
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

        # 复用当前会话中尚未执行的回程，不重新规划，不跳过垂直段和中间点。
        arm.set_speed(self.return_speed)
        for pose in plan.inbound():
            self._step("回程前复核")
            self.check()
            hand.check_hold()
            arm.wait_hand()
            if pose == plan.hover:
                title = "保持手指，垂直抬起" if missed else "垂直提起"
            else:
                self.inspect(_camera_ready)
                title = "沿原路返回，同步恢复初始高度和姿态"
            self.report(f"{tag}   {title}")
            self._move(arm, pose, "垂直抬起" if pose == plan.hover else "回程移动")
        self._step("核对回位与持球状态")
        self.check()
        hand.check_hold()
        if not at_home(arm.read(), self.home):
            raise RuntimeError("回位核对失败，未松手。")
        self.check()
        self.report("回位已核实，直接松手")
        self._step("松手")
        self.release_started = monotonic()
        self._release(arm, hand)
        self._step("松手后同步")
        arm.wait_hand()
        self._step("松手完成")

    def _release(self, arm, hand):
        hand.release()

    def _execute_pick(self, arm, hand, plan, name, target, tag):
        """手动、自动共用同一组已预检的运动和抓放指令。"""
        for pose in plan.outbound():
            self.check()
            self.report(f"{tag}   已锁定球位，移动中同步调整高度和扶正手腕，前往{BALLS[name]}上方")
            self._move(arm, pose, "去程移动", outbound=True)
            self._step("去程复核" if pose != plan.hover else "下降前复核")
        arm.wait_hand()
        self.check()
        try:
            self.inspect(_camera_ready)
        except ValueError as exc:
            raise ValueError(f"未下降。{exc}") from exc
        self.check()
        self.report(f"第 {target.cell} 格   自动垂直下降至 Z {plan.pick[2]:.3f} mm")
        self._move(arm, plan.pick, "垂直下降")
        self._step("收紧前检查")
        self.check()
        self.report(f"{BALLS[name]}收紧中，先受阻的手指保持，其余继续收紧，等待三指分别确认")
        arm.read()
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
            self._return_from_pick(arm, hand, plan, tag, missed=True)
            return UnconfirmedReturn(f"{tag}，已沿原路回到初始位置并松手。")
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
        self._return_from_pick(arm, hand, plan, tag, missed=False)
        return f"{BALLS[name]}抓放指令完成，{tag}，已回初始位置。"

    def pick(self, name, selected):
        return self._run(self._pick, name, selected)

    def _pick(self, name, selected):
        self._step("检查标定与初始位")
        self.check()
        self._step("确认球位")
        scene, target = self.inspect(lambda live: (live, visible(live, name)))
        if dist(target.table_xy, selected.table_xy) > MAX_DRIFT_MM or target.cell != selected.cell:
            raise ValueError("点击后球位变化，请重新选择。")
        self._step("计算抓取点", "球心 XY (mm)  %.3f / %.3f" % tuple(target.table_xy))
        plan_for(self.session, self.home, self.profiles, name, target, offsets=self.offsets)
        self.report(f"第 {target.cell} 格{BALLS[name]}    正在按当前球位计算往返高度和手腕朝向")
        self._step("连接机械臂")
        with Arm(self.home, self.stop, speed=self.outbound_speed, connection=self.connection) as arm:
            self._step("核对初始姿态与模式")
            if not at_home(arm.read(), self.home):
                raise ValueError("请先点击「回到初始位置」，再选择抓球。")
            self._verify_connection(arm)
            self._step("规划抓取路径")
            plan = plan_route(arm, self.session, self.home, self.profiles, name, target, scene,
                              speed=self.outbound_speed, return_speed=self.return_speed, offsets=self.offsets)
            tag = f"第 {target.cell} 格   悬停 Z {plan.hover[2]:.1f} mm"
            self._step("复核路线与球位", tag)
            self.check()
            self.report(f"{tag}   连接灵巧手，直接张开并确认到位")
            resumed_at = None
            locked = False
            known = dict(scene.balls)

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
                ball = visible(live, name)
                if dist(ball.table_xy, target.table_xy) > MAX_DRIFT_MM or ball.cell != target.cell:
                    raise ValueError("球位已变化，未出发。")
                # 不删除出发前已登记的障碍物。锁定后只按本次预检通过的路线抓放。
                for key, item in live.balls.items():
                    if key == name:
                        continue
                    if key in known and dist(item.table_xy, known[key].table_xy) > MAX_DRIFT_MM:
                        raise ValueError(f"{BALLS[key]}位置已改变，请核对现场。")
                    if dist(item.table_xy, target.table_xy) <= (DIAMETER[key]+DIAMETER[name])/2:
                        raise Blocked(f"与{BALLS[key]}过近，未下降。")
                    if key not in known:
                        raise Blocked(f"出发前新增{BALLS[key]}，请核对现场。")
                _check_drop(self.session,self.home,live.balls,name)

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
                        self.lock_view(dict(known))
                    return self._execute_pick(arm, hand, plan, name, target, tag)
            except InterruptedError as exc:
                if hand.error and not hand.error.startswith("已请求停止"):
                    raise RuntimeError(hand.error) from exc
                raise
