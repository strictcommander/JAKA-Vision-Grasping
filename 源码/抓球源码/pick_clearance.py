"""抓取时以三指中心为基准，沿完整升降行程和收紧范围核对邻球间隙。单位为毫米。"""

from math import asin, atan2, ceil, dist, cos, degrees, hypot, isfinite, pi, radians, sin, sqrt

import cv2
import numpy as np

from arm_motion import FEEDBACK_DEG, FEEDBACK_MM, HALF_TURN_DEG, MAX_PICK_TILT, POS_TOL, Unreachable, _error, _six
from ball_vision import DIAMETER, MAX_DRIFT_MM, needs_clearance
from geometry import _rotation, orientation_difference_deg
from heights import BALLS


# 从掌心量到掌外沿和三指张开最远点，单位均为毫米。
PALM_RADIUS = 50.
HAND_RADIUS = 70.
FINGER_LENGTH = 107.
PALM_HEIGHT = 110.
PAD_RADIUS = 15. / sqrt(2.)   # 正方形指截面的外接圆半径。
HAND_LENGTH = PALM_HEIGHT + FINGER_LENGTH
TRAVEL_RESERVE = 2. * FEEDBACK_MM
SWEEP_STEP = radians(4.)
BIG_BALL_GAP = 5.
# 仅用于自动抓取时低处的指部和持球投影。规划还须先扣除原有运动余量。
CONTACT_MM = 5.
PLANNED_OVERLAP_MM = CONTACT_MM - TRAVEL_RESERVE


def tip_limit(name, offsets):
    """竖直指尖基准仍由原标定给出，棒球和网球额外留出离桌间隙。"""
    table = getattr(offsets,"tip_floor_mm",None)
    if table is None:
        return None
    return table + (BIG_BALL_GAP if name in ("baseball","tennis") else 0.)


class Blocked(ValueError):
    """候选姿态或路径与邻球、桌面冲突。"""


def inclined_rpy(yaw, angle, direction):
    """在世界水平面内选择倾斜方向，整个工具轴的合成倾角受限。"""
    if not 0. <= angle <= MAX_PICK_TILT:
        raise ValueError("抓取倾角超出范围。")
    if not angle:
        return 180., 0., yaw
    a = radians(direction)
    axis = np.array((sin(a), -cos(a), 0.))
    r = cv2.Rodrigues(axis * radians(angle))[0] @ _rotation((180., 0., yaw))
    return _rpy(r)


def _rpy(r):
    return tuple(map(degrees, (atan2(r[2,1],r[2,2]), atan2(-r[2,0], hypot(r[0,0],r[1,0])),
                               atan2(r[1,0],r[0,0]))))


def split_turns(start, end):
    """生成相对转轴的另一条弧。恰好半圈时两个转向都须显式分段。"""
    angle = orientation_difference_deg(start[3:],end[3:])
    first = _rotation(start[3:])
    last = _rotation(end[3:])
    down = -sin(radians(FEEDBACK_DEG))
    if angle == 0. or max(first[2,2],last[2,2]) >= down:
        return
    relative = first.T @ last
    # 半圈的反对称部分为零，此时只需要轴线，无须区分轴的正负。
    if angle >= HALF_TURN_DEG:
        vector = cv2.Rodrigues(relative)[0].ravel()
        turns = (pi,-pi)
    else:
        vector = np.array([relative[2,1]-relative[1,2],relative[0,2]-relative[2,0],
                           relative[1,0]-relative[0,1]])
        turns = (radians(angle)-2*pi,)
    length = float(np.linalg.norm(vector))
    if not length:
        return
    axis = vector/length
    for turn in turns:
        # 不能为反向转腕把手翻到朝上。工具轴竖直分量是常量加正弦，
        # 在整个转角区间检查两端及内部极大值，不仅检查中点。
        direction = axis if turn > 0 else -axis
        base = (first[2] @ direction)*direction[2]
        x = first[2,2]-base
        y = first[2,0]*direction[1]-first[2,1]*direction[0]
        peak = atan2(y,x) % (2*pi)
        if peak <= abs(turn) and base+hypot(x,y) >= down:
            continue
        # 留出起止两端的反馈误差，避免从实际停点出发时越过半圈、改变旋转方向。
        count = ceil(abs(degrees(turn))/(HALF_TURN_DEG-2*FEEDBACK_DEG))
        yield tuple(_rpy(first @ cv2.Rodrigues(axis*(turn*i/count))[0]) for i in range(1,count))


def _distance(x, y, dx, dy):
    """点到从原点伸出的有限线段的距离。"""
    length2 = dx*dx + dy*dy
    t = min(1., max(0., (x*dx+y*dy)/length2)) if length2 else 0.
    return hypot(x-t*dx, y-t*dy)


def _fingers(mount):
    # 量到指外沿的半径已含指宽。按各指方向覆盖收紧过程，保留指根偏差。
    for angle, root_error in ((0., .2), (135., 5.), (-135., 5.)):
        a = radians(mount + angle)
        rad = PAD_RADIUS + root_error
        reach = HAND_RADIUS - rad
        yield reach*cos(a), reach*sin(a), rad


def _sweep(start, end, offset):
    """与机械臂相同的直线平移和相对轴角插值。下缘高度折算到竖直手腕的 TCP。"""
    first, last = np.array(start[:3]), np.array(end[:3])
    rotation = _rotation(start[3:])
    axis = cv2.Rodrigues(rotation.T @ _rotation(end[3:]))[0]
    angle = float(np.linalg.norm(axis))
    if orientation_difference_deg(start[3:],end[3:]) >= HALF_TURN_DEG:
        raise Unreachable("两姿态相差 180°，转腕方向不唯一。")
    n = max(1,ceil(angle/SWEEP_STEP))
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


class GraspSpace:
    def __init__(self, session, name, target, balls, grasp_xy, z, offsets, *, allow_contact=False):
        t = session.result
        self.offset = np.asarray(t["tcp_to_center_tool_mm"], dtype=float)
        reference = (_rotation(t["reference_pose"][3:]) @ self.offset)[:2]
        self.center = np.asarray(grasp_xy) + reference
        self.z = z
        self.floor = z + DIAMETER[name]
        self.table = getattr(offsets, "tip_floor_mm", None)
        self.limit = tip_limit(name,offsets)
        self.big = name in ("baseball","tennis")
        mount = getattr(offsets, "finger_yaw_deg", None)
        self.fingers = tuple(_fingers(mount)) if mount is not None else ()
        # 未知台面基准时只允许原先的正抓高度。不能据联合标定的 TCP 高度推算桌面。
        if self.table is not None and z <= self.table:
            raise Blocked(f"{BALLS[name]}抓取 Z 不高于指尖基准 Z，请核对高度。")
        if self.big and self.limit is not None and z <= self.limit:
            raise Blocked(f"{BALLS[name]}最低指尖离桌须留出 {BIG_BALL_GAP:g} mm，请核对高度。")
        self.gap = z-self.table if self.table is not None else 0.
        self.center_swing = 2.*sin(radians(FEEDBACK_DEG)/2)*float(np.linalg.norm(self.offset))
        self.tip_swing = 2.*sin(radians(FEEDBACK_DEG)/2)*HAND_RADIUS
        self.angle_error = self.center_swing + self.tip_swing
        self.margin = MAX_DRIFT_MM + TRAVEL_RESERVE + self.angle_error + max(t["max_mm"], t["check_mm"])
        self.neighbors = []
        self.obstacles = [(np.asarray(target.arm_xy)+reference, DIAMETER[name], True)]
        self.contact_indices = set()
        self.lift_gap = float("inf")
        # 只对明确识别的格内邻球使用。横移和手掌仍按完整外廓检查。
        can_touch = (allow_contact and self.fingers and self.table is not None
                     and target.inside and target.stable)
        shift = np.asarray(target.arm_xy) - grasp_xy
        for key, other in balls.items():
            if key == name or not needs_clearance(target, other):
                continue
            xy = np.asarray(other.arm_xy) + reference
            if not other.stable or not np.isfinite(xy).all():
                raise Blocked(f"{BALLS[key]}位置不稳定，无法核对指尖间隙。")
            x, y = map(float, xy-self.center)
            radius = DIAMETER[key]/2
            touch = bool(can_touch and other.inside)
            if touch:
                self.contact_indices.add(len(self.obstacles))
            # 抓起的球可能位于识别球心与已补偿的三指中心之间，检查整段。
            gap = _distance(x,y,*shift) - radius - DIAMETER[name]/2
            self.lift_gap = min(self.lift_gap,gap)
            if gap <= (-PLANNED_OVERLAP_MM if touch else MAX_DRIFT_MM):
                raise Blocked(f"提起{BALLS[name]}时可能碰到{BALLS[key]}，两球间隙不足。")
            self.obstacles.append((xy, DIAMETER[key], False))
            if hypot(x,y) <= HAND_RADIUS + radius + self.margin + FINGER_LENGTH*sin(radians(MAX_PICK_TILT)):
                self.neighbors.append((x, y, radius, touch))

    def tilt_room(self):
        """由桌面和反馈余量求指尖还能下降的距离。"""
        return self.z - max(self.limit, self.table + FEEDBACK_MM + self.angle_error)

    def pick_angles(self):
        return () if self.table is None else self._angles_for_room(self.tilt_room())

    @staticmethod
    def _angles_for_room(room):
        """整度网格之外，补查最后一个未覆盖区间的中点，不取离桌极限。"""
        if room <= 0.:
            return ()
        last = min(MAX_PICK_TILT, degrees(asin(min(1.,room/HAND_RADIUS))))
        whole = tuple(a for a in range(1, int(MAX_PICK_TILT)) if HAND_RADIUS*sin(radians(a)) < room)
        top = whole[-1] if whole else 0
        if last == MAX_PICK_TILT or last <= top:
            return whole[::-1]
        return (*reversed(whole), (top+last)/2.)

    def vertical_swing(self, angle):
        """转动误差对三指中心高度的影响上界，覆盖所有偏航和倾斜方向。"""
        # 中心向量水平投影至多为工具内水平长度加轴向分量的水平投影。
        # 竖直单位向量转过 e 后，水平变化为 sin(e)，竖直变化为 1-cos(e)。
        x,y,z = self.offset
        horizontal = hypot(x,y) + abs(z)*sin(radians(angle))
        e = radians(FEEDBACK_DEG)
        return min(self.center_swing,horizontal*sin(e)+float(np.linalg.norm(self.offset))*(1.-cos(e)))

    def drift_allowance(self, budget, up, angle):
        """上调后仍满足三维中心误差上限的水平余量，包含到位和转动误差。"""
        # 偏移 (d,0,up) 与转动误差合成后的长度平方不超过
        # (d+center_swing)^2 + up^2 + 2*up*vertical_swing。
        # budget 已扣除整个转动弦长，这里展开平方后只扣一次。
        rest = (budget+self.center_swing)**2 - up*(up+2.*self.vertical_swing(angle))
        return sqrt(rest)-self.center_swing if rest >= 0. else -float("inf")

    def tilt_adjustments(self, budget):
        """按指尖净空和中心偏差的共同可行区间选取抓取角，不只取区间中点。"""
        if self.big or self.table is None or self.tilt_room() > 0.:
            return
        room = self.tilt_room()
        regular = sorted(self._angles_for_room(room + budget - POS_TOL))
        # 能按原高度余量取整度时，优先沿用它。再查可行区间上沿的十分度网格。
        if regular and regular[0] == 1.:
            angle = regular.pop(0)
            yield angle, HAND_RADIUS*sin(radians(angle)) - room + POS_TOL
        for tenth in range(int(MAX_PICK_TILT*10)-1,0,-1):
            angle = tenth/10.
            dip = HAND_RADIUS*sin(radians(angle))
            up = (self.table-self.z + FEEDBACK_MM + POS_TOL
                  + self.tip_swing + self.vertical_swing(angle) + dip)
            if up > dip-room and self.drift_allowance(budget,up,angle) > 0.:
                yield angle,float(up)
                break
        for angle in regular:
            yield angle, HAND_RADIUS*sin(radians(angle)) - room + POS_TOL

    def allowed_tilt(self, angle):
        # 使用当前候选的三指中心高度，桌面基准和球心始终不变。
        if not 0. <= angle <= MAX_PICK_TILT:
            return False
        if angle == 0:
            return True
        if self.table is None:
            return False
        # 同时满足规划离桌要求和原有误差保护，执行中独立检查每次实测下缘。
        return HAND_RADIUS*sin(radians(angle)) < self.tilt_room()

    def clearance(self, r):
        """返回最小间隙。固定姿态竖直移动，水平投影覆盖下降、收紧和提起的全过程。"""
        return self._hand_gap(r, self.neighbors, self.gap, self.margin)

    def contact_gap(self, r):
        """比较候选时同时考虑指部与提球的最小间隙，负数表示投影重叠。"""
        return min(self.lift_gap, self.clearance(r) - PLANNED_OVERLAP_MM)

    def _finger_margin(self, margin, touch):
        # 只替换静态邻球余量，仍计入实测两帧间的平移和转动。
        return margin - (self.margin + PLANNED_OVERLAP_MM) if touch else margin

    def _hand_gap(self, r, neighbors, gap, margin):
        if not neighbors:
            return float("inf")
        tilt = hypot(r[0,2], r[1,2])
        # 将从张开位置到中心的整条线段加厚，包含指截面、指根和倾斜引起的水平位移。
        extent = FINGER_LENGTH*tilt
        fingers = [(r[0,0]*a+r[0,1]*b, r[1,0]*a+r[1,1]*b, rad)
                   for a,b,rad in self.fingers]
        palm_low = gap - FINGER_LENGTH*r[2,2] - PALM_RADIUS*tilt
        best = float("inf")
        for x,y,radius,touch in neighbors:
            if palm_low <= 2*radius + margin:
                best = min(best, hypot(x,y)-PALM_RADIUS-HAND_LENGTH*tilt-radius-margin)
            if fingers:
                reserve = self._finger_margin(margin,touch)
                reach = extent
                if touch and r[2,2] < 0.:
                    # 与斜降预检一致，球顶以上的指段不可能触球。球顶仍加完整误差余量。
                    height = 2.*radius + margin - gap + HAND_RADIUS*tilt
                    if height < 0.:
                        continue
                    reach = min(extent, height * tilt / -r[2,2])
                for dx,dy,rad in fingers:
                    best = min(best, _distance(x,y,dx,dy)-(rad+reach)-radius-reserve)
            else:
                best = min(best, hypot(x,y)-HAND_RADIUS-extent-radius-margin)
        return best

    def check_feedback(self, a, b, drift, *, vertical, lifting, crossing=False, continuous=False):
        """连续横移逐帧核对手部净空，其他动作在越出预留范围时复核。"""
        # 原有升降与横移的偏差界线只决定何时启用实测几何复核，不能据此停车。
        # 转腕会改变指尖位置，即使工具点没有侧偏也要按两次实测角度核对整段扫掠。
        if not (continuous or crossing or (vertical and self.contact_indices)) and drift <= (
                FEEDBACK_MM + POS_TOL if vertical else TRAVEL_RESERVE):
            return
        if not vertical:
            if not self._travel_sweep(a, b, reserve=0.):
                raise RuntimeError("实测手部横移或原地升降时与台面或球的间隙不足。")
            return
        # 低处允许接近目标球。重算全部邻球，不能复用按原中心筛选的近邻列表。
        r = _rotation(a[3:])
        center = np.asarray(a[:3]) + r @ self.offset
        # 按前一帧的手部外廓加厚，覆盖两帧间的平移以及相对轴角转动。
        turn = float(np.linalg.norm(cv2.Rodrigues(r.T @ _rotation(b[3:]))[0]))
        reach = float(np.linalg.norm(self.offset)) + HAND_RADIUS + HAND_LENGTH
        swing = 2.*sin(turn/2.)*reach
        center[:2] += (np.asarray(b[:2])-a[:2])/2.
        margin = self.margin - TRAVEL_RESERVE + dist(a[:2], b[:2])/2. + swing
        gap = self.gap + center[2] + self.offset[2] - self.z - max(0., a[2]-b[2]) - swing
        neighbors = [(xy[0]-center[0],xy[1]-center[1],diameter/2.,i in self.contact_indices)
                     for i,(xy,diameter,own) in enumerate(self.obstacles) if not own]
        if self._hand_gap(r, neighbors, gap, margin) <= 0.:
            raise RuntimeError("实测升降时手指或手掌与邻球的间隙不足。")
        if lifting:
            # 抓稳与否都按可能持球检查，球心可在视觉中心和补偿后的中心之间。
            target, diameter, _ = self.obstacles[0]
            shift = target - self.center
            if any(_distance(x,y,*shift) <= radius + diameter/2. + self._finger_margin(margin,touch)
                   for x,y,radius,touch in neighbors):
                raise RuntimeError("实测提起时所持球与邻球的间隙不足。")

    def approach_rise(self, tilt):
        # 横移插值的弧弦误差也会作用于悬停端点，预留其上界，不改变抓取点。
        arc = (float(np.linalg.norm(self.offset))+HAND_RADIUS+HAND_LENGTH)*SWEEP_STEP**2/8.
        return self.min_rise(tilt) + arc

    def straightening_clear(self, gap, degrees_tilt, rise, end_tilt=0.):
        """悬停与抓取绕同一水平轴。按整段连续姿态验证下降及原路提起。"""
        if (self.table is None or not 0. <= end_tilt < degrees_tilt <= MAX_PICK_TILT
                or not self.allowed_tilt(end_tilt)):
            return False
        angle, start = radians(degrees_tilt), radians(end_tilt)
        change = angle-start
        radius = float(np.linalg.norm(self.offset))
        sag = radius * change**2 / 8.
        # 从抓取端反向看，最低下缘向上单调，故整段最低点在抓取端。
        climb = rise - HAND_RADIUS*change
        if climb <= radius*change**2/2.:
            return False
        if not self.neighbors:
            return True
        palm = self.gap + FINGER_LENGTH*cos(angle) - PALM_RADIUS*sin(angle) - sag
        top = max(2*r for _,_,r,_ in self.neighbors) + self.margin
        if palm <= top:
            shift = HAND_LENGTH*sin(angle)
        else:
            shift = FINGER_LENGTH*sin(angle)
            if self.big or end_tilt > 0.:
                # t 从抓取端 0 到悬停端 1。只计算不高于邻球顶面及误差带的指段。
                # 其侧移上界为 (h-climb*t)*(start+change*t)/cos(angle)，
                # 来自轴向高度下界和 sin(x) <= x。取抛物线在整个区间的最大值。
                h = max(0.,top-self.gap+HAND_RADIUS*sin(start)+sag)
                t = min(1.,max(0.,.5*(h/climb-start/change)))
                shift = min(shift,(h-climb*t)*(start+change*t)/cos(angle))
        return gap > shift + HAND_RADIUS*(1.-cos(angle)) + sag

    def min_rise(self, tilt):
        """由悬停端点处的手部投影求必要升高量。整段扫掠另行检查。"""
        radius = HAND_RADIUS + HAND_LENGTH*tilt + self.margin
        return max((diameter + TRAVEL_RESERVE + self.angle_error + HAND_RADIUS*tilt
                    - (self.gap if own else 0.) for xy,diameter,own in self.obstacles
                    if dist(self.center,xy) <= radius + diameter/2.), default=0.)

    def travel_clear(self, points, *, lift_from=None):
        # 去程和回程分别核对；即使未确认抓稳，也按可能持球检查净空。
        if lift_from is not None:
            if lift_from[:2] != points[0][:2] or lift_from[3:] != points[0][3:]:
                return False
            points = (lift_from, *points)
        for index,(a,b) in enumerate(zip(points,points[1:])):
            if not (index == 0 and lift_from is not None):
                if min(a[2],b[2]) < self.floor+TRAVEL_RESERVE-1.e-8:
                    return False
            if not self._travel_sweep(a, b, reserve=TRAVEL_RESERVE):
                return False
        return True

    def blend_tolerance(self, a, mid, b):
        """高处两段直线在转腕点可预留的过渡范围，单位毫米。零表示不可连续过点。"""
        try:
            a, mid, b = map(_six, (a, mid, b))
        except (TypeError, ValueError, OverflowError):
            return 0.
        # 水平前进，两边均要容得下过渡区和端点反馈误差。共线时也可能改变转腕进度。
        u = (mid[0]-a[0], mid[1]-a[1])
        v = (b[0]-mid[0], b[1]-mid[1])
        dot = u[0]*v[0] + u[1]*v[1]
        # 三维转向超过直角时，圆弧切点到中点的距离会大于过渡半径。
        dot3 = dot + (mid[2]-a[2])*(b[2]-mid[2])
        if (not isfinite(dot) or not isfinite(dot3) or dot <= 0. or dot3 < 0.
                or min(hypot(*u), hypot(*v)) <= 2.*FEEDBACK_MM):
            return 0.
        d1, angle1 = _error(a, mid)
        d2, angle2 = _error(mid, b)
        reach = float(np.linalg.norm(self.offset)) + HAND_RADIUS + HAND_LENGTH
        if (not all(map(isfinite, (d1, d2, angle1, angle2, reach, self.floor, self.margin, self.gap)))
                or self.limit is not None and not isfinite(self.limit)
                or any(not all(map(isfinite, (*xy, d))) for xy,d,_ in self.obstacles)):
            return 0.
        try:
            if not self.travel_clear((a, mid, b)):
                return 0.
        except Unreachable:
            return 0.
        rate = angle1/d1 + angle2/d2
        upper = min(FEEDBACK_MM, mid[2]-self.floor-TRAVEL_RESERVE)
        if rate:
            upper = min(upper, FEEDBACK_DEG/rate)
        if upper <= 0.:
            return 0.

        def clear(tol):
            # 两边相对中点的转角上界相加，以弧长覆盖整手外廓的转动，再叠加平移。
            extra = tol*(1. + radians(rate)*reach)
            return self._travel_sweep(mid, mid, reserve=TRAVEL_RESERVE+extra)

        if clear(upper):
            return upper
        # 预留越大，净空要求越高。二分到 0.001 毫米，只取已核准的下界。
        lower = 0.
        while upper-lower > .001:
            trial = (lower+upper)/2.
            if clear(trial):
                lower = trial
            else:
                upper = trial
        return lower

    def _travel_sweep(self, a, b, *, reserve):
        # 预检时留出位置误差；实测轨迹已包含实际偏移，保留标定、球位和角度余量。
        margin = self.margin - TRAVEL_RESERVE + reserve
        for left,right,z0,z1,error in _sweep(a,b,self.offset):
            if self.limit is not None and min(z0,z1) <= self.limit+reserve+self.angle_error:
                return False
            for xy,diameter,own in self.obstacles:
                floor = self.z + diameter + reserve + self.angle_error
                if own:
                    floor -= self.gap
                if min(z0,z1) >= floor:
                    continue
                interval = _overlap(left,right,xy,HAND_RADIUS+diameter/2+error+margin)
                if interval and min(z0+u*(z1-z0) for u in interval) < floor-1.e-8:
                    return False
        return True
