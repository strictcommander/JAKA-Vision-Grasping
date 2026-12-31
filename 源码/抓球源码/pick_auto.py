"""自动抓球。只有自动按钮启动的任务可以使用预检路线发起动作。"""

from collections.abc import Mapping
from concurrent.futures import ThreadPoolExecutor, wait
from dataclasses import dataclass, replace
from copy import copy
from math import dist
from time import monotonic
from types import MappingProxyType

from arm_motion import Arm, Unreachable
from geometry import _rotation
from pick_clearance import Blocked, PLANNED_OVERLAP_MM
from pick_score import ROUND_SECONDS, choose, drop_distance, estimate, home_xy
from ball_vision import DIAMETER, MAX_GAP_S, MIN_FRAMES, MIN_SPAN_S
from grip_motion import Gripper
from pick_task import (BALLS, PendingFrame, Task, UnconfirmedReturn, _camera_ready, CENTER_TOLERANCE_MM, center_feedback_mm,
                       _check_drop, _fresh, at_home, plan_route, visible)


ORDER = ("baseball", "tennis", "pingpong")
# 只收紧自动路线的复用条件，不改变相机稳定判据或避障余量。
REUSE_MM = 2.


def in_grid(scene):
    return tuple(name for name in ORDER if name in scene.balls and scene.balls[name].inside)


def _grid_view(scene):
    # 保留所有完整球位供间距与放球点检查，不把画面边缘的格外残影计作遗漏。
    if getattr(scene,"grid_issues",None) is not None and scene.issues != scene.grid_issues:
        return replace(scene,issues=scene.grid_issues)
    return scene


def available(scene):
    """只接收本帧内稳定、未锁定的九宫格目标。"""
    scene = _grid_view(scene)
    _fresh(scene)
    names = in_grid(scene)
    for name,b in scene.balls.items():
        if not b.stable:
            raise PendingFrame(f'{BALLS[name]}的位置仍在变化。')
    return names


def scene_positions(scene):
    # 格外的完整球也可能位于机械臂路径下方。只记录几何数据，不保留相机画面。
    return MappingProxyType({name:(ball.cell, tuple(ball.table_xy)) for name,ball in scene.balls.items()})


def same_positions(positions, scene):
    # 每次都对照原始规划帧，复用时不移动基准。
    return (positions.keys() == scene.balls.keys() and
            all(cell == scene.balls[name].cell and dist(xy,scene.balls[name].table_xy) < REUSE_MM
                for name,(cell,xy) in positions.items()))


@dataclass(frozen=True)
class Route:
    name: str
    positions: Mapping
    plan: object
    path: object
    center_allowance: float = CENTER_TOLERANCE_MM
    crowded: bool = False
    gap: float = float("inf")

    @classmethod
    def from_scene(cls, scene, name, plan, path, *, feedback=0., crowded=False):
        budget = CENTER_TOLERANCE_MM - getattr(plan,"shift_mm",0.) - feedback
        if not -1.e-9 <= budget <= CENTER_TOLERANCE_MM:
            raise Blocked("抓取中心偏差已超出允许范围。")
        gap = plan.geometry.contact_gap(_rotation(plan.pick[3:])) if crowded else float("inf")
        return cls(name, scene_positions(scene), plan, path, max(0.,budget), crowded, gap)

    @property
    def center(self):
        return self.positions[self.name][1]

    @property
    def cell(self):
        return self.positions[self.name][0]

    def covers_scene(self, scene):
        if not same_positions(self.positions,scene):
            return False
        drift = dist(self.center,scene.balls[self.name].table_xy)
        if drift > self.center_allowance:
            return False
        # 两球可能相向移动。出发前不能因复用旧路线耗尽预留的运动余量。
        return not self.crowded or all(
            drift + dist(xy,scene.balls[k].table_xy) < self.gap + PLANNED_OVERLAP_MM
            for k,(_,xy) in self.positions.items() if k != self.name)


class BoardCheck:
    """复查时要求多张不同的新帧，瞬间遮挡或重复读取同一帧不能判空。"""

    def __init__(self, since):
        self.since = since
        self.last = self.first = None
        self.names = None
        self.count = 0

    def __call__(self, scene):
        _camera_ready(scene)
        scene = _grid_view(scene)
        if scene.at < self.since or self.last is not None and scene.at <= self.last:
            raise PendingFrame("等待新画面。")
        names = in_grid(scene)
        if (scene.locked or scene.issues or self.names != names or
                self.last is not None and scene.at-self.last > MAX_GAP_S):
            self.count = 0
        self.last = scene.at
        if scene.locked or scene.issues:
            raise PendingFrame("等待无遮挡的九宫格。")
        if not self.count:
            self.first, self.names = scene.at, names
        self.count += 1
        if self.count < MIN_FRAMES or scene.at-self.first < MIN_SPAN_S:
            raise PendingFrame("复查九宫格内的球。")
        return scene, available(scene)


class Forecast(dict):
    """每种剩余球组合都有独立预检。字典部分仅对应当前看见的所有球。"""

    def __init__(self, scene, speeds):
        super().__init__()
        self.speeds = speeds
        self.positions = scene_positions(scene)
        self.paths = {}
        self.failures = {}
        self.near_first = False

    @property
    def recheck_after_release(self):
        return self.near_first or any(route.crowded for route in self.paths.values())

    def compatible(self, arm, scene):
        # 只允许已经按该组合重新预检过的球消失，格外的障碍也要逐个核对。
        left = frozenset(in_grid(scene))
        expected = {k:v for k,v in self.positions.items() if v[0] is None or k in left}
        return (same_positions(expected,scene)
                and all(arm.route_valid(r.path) and (subset != left or r.covers_scene(scene))
                        for (subset,_),r in self.paths.items()))

    def matches(self, arm, scene):
        left = frozenset(in_grid(scene))
        return (self.compatible(arm,scene)
                and all((left,n) in self.paths or (left,n) in self.failures for n in left))

    def schedule(self, task, names, remaining, rate, tried=()):
        times = {key:estimate(r.plan,task.profiles[r.name],task.outbound_speed,
                              task.return_speed,task.grip_speed,rate=rate) for key,r in self.paths.items()}
        return choose(names,times,remaining,drop_distance(task.session,task.home),tried=tried)


class Checks:
    """同一次待机计算里，只有全部路点逐项一致时才复用整条往返预检。"""

    def __init__(self, arm, task):
        self.arm, self.task = arm, task
        self.reachable = {}
        self.checked = {}

    def can_reach(self, pose):
        self.task._check_time()
        if pose not in self.reachable:
            self.reachable[pose] = self.arm.can_reach(pose)
        return self.reachable[pose]

    def preflight(self, poses, *, home_end):
        self.task._check_time()
        key = tuple(poses)
        if key not in self.checked:
            if self.task.progress is not None:
                self.task._progress(self.done, f"核对{self.label}往返路线")
            self.arm.preflight(key,home_end=home_end)
            self.checked[key] = self.arm.take_route()
        self.path = self.checked[key]


class ChangedBeforeDeparture(Exception):
    """尚未发令，目标位置或剩余时间已改变。"""


class TimeUp(Exception):
    """只在尚未出发时结束选序，已经开始的抓放继续遵守原有保护。"""


class NoRoute(Blocked):
    """当前组合中没有任何球通过往返预检。"""


class Automatic(Task):
    first_only = False
    ahead = None
    deadline = None
    _cancel_prediction = None
    progress = None
    _ball_count = 0

    def _progress(self, done, label):
        if self.progress is not None:
            # 确认现场、逐球路线、张手、最后复核。只有完成的步骤才计入进度。
            self.progress(done,self._ball_count+3,label)

    def _check_time(self):
        if self.stop.is_set() or (self._cancel_prediction is not None and self._cancel_prediction.is_set()):
            raise InterruptedError("已请求停止。")
        if self.deadline is not None and monotonic() >= self.deadline:
            raise TimeUp

    def _at_home(self, arm):
        if not at_home(arm.read(), self.home):
            raise ValueError("请先回到初始位置，再自动抓取。")

    def _start_ahead(self, pool, scene, name, book, arm):
        # 首条指令发出前若手部暂停，恢复后会再次进入出发复核，旧预测必须撤销。
        self._finish_ahead()
        # 用出发前最后一帧预测移走本球后的现场。抓空时实景仍有本球，不能沿用。
        view = replace(scene,frame=None,balls={k:v for k,v in scene.balls.items() if k!=name})
        left = frozenset(in_grid(view))
        if not left:
            return
        if book.compatible(arm,view) and any((left,ball) in book.paths for ball in left):
            if self.log is not None:
                self.log.event("下一球路线已就绪","已预检移走本球后的完整往返，松手后复核球位")
            return
        if book.matches(arm,view):
            return
        future = copy(self)
        future.first_only = True
        future.ahead = future.standby = future.connection = future.log = None
        future.camera = future.report = future.progress = None
        tried = frozenset(getattr(self,"_tried",())) & left
        if tried == left:
            tried = frozenset()
        def calculate(planner):
            future._cancel_prediction = planner.cancel
            return future._forecast(planner,view,{},tried)
        arm.start_prediction(pool,calculate)
        self.ahead = arm,scene_positions(view),(self.outbound_speed,self.return_speed,self.grip_speed)
        if self.log is not None:
            self.log.event("开始预检下一球",f"按移走{BALLS[name]}后的球位计算完整往返")

    def _finish_ahead(self, scene=None):
        if self.ahead is None:
            return None
        (arm,positions,speeds),self.ahead = self.ahead,None
        valid = (scene is not None and same_positions(positions,scene)
                 and speeds == (self.outbound_speed,self.return_speed,self.grip_speed))
        finished = arm.prediction.done()
        if valid and not finished:
            self.report("球位复核通过，正在完成下一球六轴预检")
            if self.log is not None:
                self.log.event("下一球仍在预检","球位复核通过，沿用已有计算进度")
        book = arm.finish_prediction(accept=valid)
        if book is not None and not book.compatible(arm,scene):
            book = None
        if self.log is not None and scene is not None:
            if book is None:
                note = "球位、误差预算或参数变化，废弃提前预检"
            else:
                drift = max(dist(xy,scene.balls[k].table_xy) for k,(_,xy) in positions.items())
                note = ("回位前已算完" if finished else "回位后算完") + f"，最大球位变化 {drift:.3f} mm"
            self.log.event("下一球预检结果",note)
        return book

    def _crowded_route(self, checks, view, names, tried):
        """常规路线全部失败后，比较各球经过完整往返预检的最佳指缝。"""
        choices = []
        for name in names:
            self._check_time()
            if self.progress is not None:
                checks.done = 1 + self._ball_count - len(names)
                checks.label = f"邻球过近 · {BALLS[name]} · {view.balls[name].cell} 格"
                self._progress(checks.done,checks.label)
            try:
                target = visible(view,name,now=view.at,allow_contact=True)
                steps = plan_route(checks,self.session,self.home,self.profiles,name,target,view,
                                   speed=self.outbound_speed,return_speed=self.return_speed,
                                   offsets=self.offsets,incremental=True,allow_contact=True)
                for plan in steps:
                    self._check_time()
                    if plan is not None:
                        break
                else:
                    raise RuntimeError("往返预检未给出结果。")
            except (Blocked,Unreachable):
                continue
            item = Route.from_scene(view,name,plan,checks.path,crowded=True,
                                    feedback=center_feedback_mm(self.session))
            duration = estimate(plan,self.profiles[name],self.outbound_speed,self.return_speed,
                                self.grip_speed,rate=checks.arm.speed_ratio)
            choices.append(((name in tried,-item.gap,duration.release),duration.lift,item))
        remaining = ROUND_SECONDS if self.deadline is None else self.deadline-monotonic()
        possible = [choice for choice in choices if choice[1] <= remaining]
        if choices:
            # 没有足够时间时交给选序统一处理，绝不直接发令。
            return min(possible or choices,key=lambda choice:choice[0])[2]

    def _forecast(self, arm, scene, previous, tried=(), *, near_first=False):
        speeds = self.outbound_speed,self.return_speed
        predicted = self._finish_ahead(scene)
        if predicted is not None:
            previous = predicted
        initial = frozenset(in_grid(scene))

        def enough(book):
            if not (near_first or self.first_only or self.deadline is not None):
                return False
            for name in initial:
                item = book.paths.get((initial,name))
                if item is None or name in tried:
                    continue
                duration = estimate(item.plan,self.profiles[name],*speeds,self.grip_speed,rate=arm.speed_ratio)
                remaining = ROUND_SECONDS if self.deadline is None else self.deadline-monotonic()
                if duration.lift <= remaining:
                    return True
            return False

        if isinstance(previous,Forecast) and previous.speeds == speeds:
            if previous.matches(arm,scene) or (previous.compatible(arm,scene) and enough(previous)):
                return previous
        book = Forecast(scene,speeds)
        book.near_first = near_first
        checks = Checks(arm,self)
        pending = [initial]
        done = set()
        while pending:
            left = pending.pop()
            if not left or left in done:
                continue
            done.add(left)
            view = replace(scene,balls={k:b for k,b in scene.balls.items() if not b.inside or k in left})
            names = list(in_grid(view))
            if near_first:
                # 比较初始位三指中心到球的远侧边缘，距离近、半径小的球优先。
                origin = home_xy(self.session, self.home)
                names.sort(key=lambda n: (dist(origin,view.balls[n].table_xy)+DIAMETER[n]/2, DIAMETER[n]))
            blocked = False
            # 已试过的球留到其余球确实不可抓时再考虑，避免漏抓后独占全轮。
            for retry in (False,True):
                searches = {}
                for name in names:
                    if (name in tried) != retry:
                        continue
                    self._check_time()
                    try:
                        target = visible(view,name,now=view.at)
                        searches[name] = plan_route(checks,self.session,self.home,self.profiles,name,target,view,
                            speed=speeds[0],return_speed=speeds[1],offsets=self.offsets,incremental=True)
                    except (Blocked,Unreachable) as exc:
                        blocked |= isinstance(exc,Blocked)
                        book.failures[left,name] = str(exc)
                # 在同一控制器线程交替推进，成功时 take_route 已取走本球完整的预检队列。
                while searches:
                    # 逐球重算时先算完优先球，避免容易求解的大球抢先。
                    batch = (next(iter(searches.items())),) if near_first else tuple(searches.items())
                    for name,steps in batch:
                        self._check_time()
                        if enough(book):
                            return book
                        try:
                            if self.progress is not None:
                                checks.done = 1 + self._ball_count - len(left)
                                checks.label = f"{BALLS[name]} · {view.balls[name].cell} 格"
                            plan = next(steps)
                        except (Blocked,Unreachable) as exc:
                            del searches[name]
                            blocked |= isinstance(exc,Blocked)
                            book.failures[left,name] = str(exc)
                            continue
                        if plan is None:
                            continue
                        del searches[name]
                        item = Route.from_scene(view,name,plan,checks.path,
                                                feedback=center_feedback_mm(self.session))
                        book.paths[left,name] = item
                        if left == initial:
                            book[name] = item
                        if enough(book):
                            return book
                        if not self.first_only and self.deadline is None:
                            pending.append(left-{name})
            if (blocked and len(names)>1 and all((left,n) in book.failures for n in names)
                    and self.offsets.finger_yaw_deg is not None and self.offsets.tip_floor_mm is not None):
                item = self._crowded_route(checks,view,names,tried)
                if item is not None:
                    del book.failures[left,item.name]
                    book.paths[left,item.name] = item
                    if left == initial:
                        book[item.name] = item
            if self.deadline is not None or self.first_only:
                break
        if not book and initial:
            raise NoRoute("没有可抓路线。" + " ".join(dict.fromkeys(book.failures.values())))
        return book

    def prepare(self, scene, previous):
        """待机只读规划，不连接灵巧手，不设置机械臂运行模式。"""
        self.check()
        scene = _grid_view(scene)
        available(scene)
        if isinstance(previous,Forecast) and not same_positions(previous.positions,scene):
            previous = {}
        with Arm(self.home,self.stop,speed=self.outbound_speed,connection=self.connection) as arm:
            self._at_home(arm)
            if self.standby:
                with self.standby.timed("自动抓取顺序预检") as note:
                    book = self._forecast(arm,scene,previous)
                    note.append(f"已核对 {len(book.paths)} 条路线")
                    return book
            return self._forecast(arm,scene,previous)

    def _complete_order(self, arm, scene, book):
        """按预计移球顺序只补齐选中的往返，不枚举已无需执行的排列。"""
        view = scene
        while len(names := in_grid(view)) > 1:
            self._check_time()
            order = book.schedule(self,names,ROUND_SECONDS,arm.speed_ratio).order
            if not order:
                raise Blocked("在两分钟内未找到下一球的可执行路线。")
            removed = order[0]
            if book.paths[frozenset(names),removed].crowded:
                break
            view = replace(view,frame=None,balls={k:v for k,v in view.balls.items() if k!=removed})
            left = frozenset(in_grid(view))
            if book.compatible(arm,view) and any((left,n) in book.paths for n in left):
                continue
            self._progress(1+self._ball_count-len(left),f"{BALLS[removed]}已通过，计算下一球")
            self.report(f"运动前检查    正在预检移走{BALLS[removed]}后的 {len(left)} 颗球")
            try:
                part = self._forecast(arm,view,{})
            except NoRoute as exc:
                # 只有模拟移球后的无解可以改为逐球检查。首球必须从尚未移球的现场重新求解。
                self.report(f"后续路线未算通，先抓近、小的球，放球后重算。{exc}")
                return self._forecast(arm,scene,{},near_first=True)
            book.paths.update(part.paths)
            book.failures.update(part.failures)
        return book

    def check_before_motion(self, routes, preparing=None):
        """只供用户主动点击。在初始位核对选定顺序和张手，不装载或执行运动。"""
        if not self.standby or not self.standby.status()[1]:
            raise ValueError("请确认设备连接并回到初始位置。")
        self.first_only = True
        with self.standby.timed("运动前检查") as note:
            if preparing is not None:
                routes = preparing.result()
            self.check()
            scene,names = self.inspect(BoardCheck(0.))
            if not names:
                raise ValueError("九宫格内没有稳定识别的球。")
            self._ball_count = len(names)
            self._progress(0,"确认球位和机械臂初始位")
            if isinstance(routes,Forecast) and not same_positions(routes.positions,scene):
                routes = {}
            with Arm(self.home,self.stop,speed=self.outbound_speed,connection=self.connection) as arm:
                self._at_home(arm)
                if not arm.watchdog_ready:
                    raise ValueError("原机械臂连接已失效，请重新读取。")
                self._progress(1,"计算首球路线")
                book = self._forecast(arm,scene,routes)

                def verify():
                    self.check()
                    self._at_home(arm)
                    current = self.camera()
                    if (not available(current) or not same_positions(book.positions,current)
                            or not book.compatible(arm,current) or not arm.watchdog_ready):
                        raise ValueError("球位或连接已变化，请重新检查。")
                    if not book.schedule(self,names,ROUND_SECONDS,arm.speed_ratio).order:
                        raise ValueError("按当前速度预计两分钟内无法提起首球。")

                arm.check_mode()
                verify()
                book = self._complete_order(arm,scene,book)
                verify()
                label = "先抓首球，放球后重算后续路线" if book.recheck_after_release else f"{len(names)} 颗球路线已核对"
                self._progress(len(names)+1,f"{label}，正在张手")
                self.report("正在张开三指，机械臂保持不动。")
                self.standby.hand.prepare_open(self.stop)
                self._progress(len(names)+2,"三指已张开，复核现场")
                verify()
                if not self.standby.hand.opened():
                    raise ValueError("三指未保持张开，请重新读取。")
                self._progress(len(names)+3,"检查通过")
                note.append(f"已核对 {len(book.paths)} 条往返，三指已张开")
                return book

    def automatic(self, routes, preparing=None):
        if self.deadline is None:
            self.deadline = monotonic() + ROUND_SECONDS
        return self._run(self._timed,routes,preparing)

    def _timed(self, routes, preparing):
        try:
            return self._automatic(routes,preparing)
        except TimeUp:
            return UnconfirmedReturn("已到两分钟，未再出发。")

    def _selection(self, arm, book, names, tried=()):
        self._check_time()
        remaining = self.deadline-monotonic()
        decision = book.schedule(self,names,remaining,arm.speed_ratio,tried)
        if decision.order:
            sequence = " → ".join(BALLS[k] for k in decision.order)
            note = f"剩 {remaining:.0f} 秒   {sequence}   预计可争取 {decision.points} 分"
            self.report(f"自动选序   {sequence}   预计可争取 {decision.points} 分")
            if self.log is not None:
                self.log.event("自动选序", f"{note}，预计往返 {decision.seconds:.1f} 秒")
        return decision.order

    def _automatic(self, routes, preparing):
        if preparing is not None:
            self._step("等候首球预检")
            _,pending = wait([preparing],timeout=max(0.,self.deadline-monotonic()))
            if pending:
                # 此时只读预检还没结束，先等它交还机械臂连接。
                self.stop.set()
                try:
                    preparing.result()
                except InterruptedError:
                    pass
                raise TimeUp
            routes = preparing.result()
        self._step("核对初始位和球位")
        self.check()
        scene, names = self.inspect(lambda live: (_grid_view(live), available(live)))
        if not names:
            raise ValueError("九宫格内没有稳定识别的球。")
        self._step("复核机械臂预连接" if self.standby else "连接机械臂")
        with (Arm(self.home, self.stop, speed=self.outbound_speed, connection=self.connection) as arm,
              ThreadPoolExecutor(max_workers=1, thread_name_prefix="只读状态") as reader):
            self.reader = reader
            # 进入会话时刚完成整套停稳、位姿、关节和正解检查，直接验这次实测起点。
            if not at_home(arm.origin(), self.home):
                raise ValueError("请先回到初始位置，再自动抓取。")
            # 已提前张手时，接管只读反馈。模式复核与手部、相机复核重叠，出发前仍须通过。
            opened = (self.standby is not None and arm.watchdog_ready
                      and self.standby.hand.opened() is True)
            if opened:
                mode = arm.read_mode_while_opening(reader)
            else:
                self._verify_connection(arm)
            self._step("复核已规划路径")
            book = self._forecast(arm,scene,routes)
            order = self._selection(arm,book,names)
            if not order:
                return UnconfirmedReturn("剩余时间预计不够提起一球，未出发。")
            self.check()
            self._step("复核灵巧手预连接" if self.standby else "连接灵巧手")
            self.report("路线预检完成，核对灵巧手")
            resumed_at = None

            def pause(reason):
                arm.pause_hand(reason)
                if self.log is not None:
                    self.log.event("通信暂停", reason)
                self.report(f"通信暂停   {reason}")

            def resume():
                nonlocal resumed_at
                resumed_at = monotonic()
                arm.resume_hand()
                if self.log is not None:
                    self.log.event("通信恢复")
                self.report("通信恢复   正在复核现场")

            def verify_resume():
                self.check()
                self.inspect(_camera_ready, since=resumed_at)

            arm.verify_resume = verify_resume
            connect = self.standby.take if self.standby else Gripper
            hand = connect(self.profiles[order[0]], self.stop, speed=self.grip_speed,
                           close_max_lead=self.offsets[order[0]].close_max_lead,
                           on_pause=pause, on_resume=resume)
            if self.log is not None:
                hand.trace = self.log.hand_event
            try:
                with hand:
                    self._step("复核初始位" if opened else "张开前检查")
                    self._at_home(arm)
                    board = None
                    if opened:
                        self._step("复核现场和三指张开状态")
                        board = self.inspect(BoardCheck(0.))
                        mode.result()
                        # 等模式期间持续监测开度，临出发才读取空载压力基线。
                        hand.open()
                    else:
                        self._step("张开三指")
                        mode = arm.read_mode_while_opening(reader)
                        hand.open()
                        mode.result()
                    arm.wait_hand()
                    with ThreadPoolExecutor(max_workers=1, thread_name_prefix="下一球预检") as pool:
                        try:
                            return self._rounds(arm,hand,names,book,order[0],pool,board)
                        finally:
                            hand.service_prediction = None
                            # 即使现场核对或状态提示抛错，也必须在退出线程池前解除等待计算的请求。
                            self.ahead = None
                            arm.finish_prediction(accept=False)
            except InterruptedError as exc:
                if hand.error and not hand.error.startswith("已请求停止"):
                    raise RuntimeError(hand.error) from exc
                raise

    def _release(self, arm, hand):
        mode = arm.read_mode_while_opening(self.reader) if self.more_in_round else None
        hand.release()
        if mode is not None:
            mode.result()

    def _target(self, route, since):
        # 松手后已通过连续帧复查，出发前用最新画面再次核对。
        board = BoardCheck(since)
        def acquire(scene):
            _camera_ready(scene)
            scene = _grid_view(scene)
            if scene.at < since or scene.locked or scene.issues:
                raise PendingFrame("等待回位后的球位。")
            if route.name in in_grid(scene):
                return scene, visible(scene,route.name,allow_contact=route.crowded) if route.covers_scene(scene) else None
            board(scene)
            return scene, None
        return self.inspect(acquire)

    def _rounds(self, arm, hand, names, book, profile, pool, board=None):
        attempts = uncertain = 0
        round_no = 1
        tried = set()
        since = 0.
        released = False
        near_first = book.near_first
        while names:
            self.check()
            self._check_time()
            self._step("复查九宫格", f"第 {round_no} 轮")
            if board is None:
                scene,names = self.inspect(BoardCheck(since))
            else:
                # 若等待模式期间相机已更新，必须在新帧上再次核对球位。
                previous,_ = board
                board = None
                scene,names = self.inspect(lambda live: (_grid_view(live), available(live)))
                if not same_positions(scene_positions(previous),scene):
                    scene,names = self.inspect(BoardCheck(since))
            if not names:
                break
            if tried.issuperset(names):
                tried.clear()
                round_no += 1
            self._step("核对下一球六轴路线")
            self.report("球位已复查，正在核对六轴路线")
            try:
                book = self._forecast(arm,scene,book,tried,near_first=near_first)
            except NoRoute as exc:
                if not attempts:
                    raise
                return UnconfirmedReturn(f"已完成 {attempts} 次抓放，{uncertain} 次未确认抓稳。{exc}")
            hand.service_prediction = None
            order = self._selection(arm,book,names,tried)
            if not order:
                reasons = [book.failures[(frozenset(names),n)] for n in names
                           if (frozenset(names),n) in book.failures]
                why = " ".join(reasons) if len(reasons)==len(names) else "剩余时间预计不够再提起一球。"
                return UnconfirmedReturn(f"已完成 {attempts} 次抓放，{uncertain} 次未确认抓稳。{why}")
            name = order[0]
            self.more_in_round = len(names)>1
            route = book.paths[frozenset(names),name]
            if self.log is not None:
                self.log.select_ball(round_no,BALLS[name],route.cell)
            if released or name != profile:
                self._step("切换抓取参数",BALLS[name])
                hand.next_ball(self.profiles[name],close_max_lead=self.offsets[name].close_max_lead)
                arm.wait_hand()
                profile = name
                released = False
            arm.set_speed(self.outbound_speed)
            self._step("出发前复核", f"{BALLS[name]}  第 {route.cell} 格")
            arm.wait_hand()
            self.check()
            def verify():
                latest,target = self._target(route,since)
                if target is None:
                    return False
                _check_drop(self.session,self.home,latest.balls,name)
                self.check()
                self._check_time()
                return True
            if not arm.use_route(route.path,verify=verify):
                # 未出发，只有新画面完整核对后才能重选。出发后不再换目标或换路线。
                continue
            self._check_time()
            tag = f"第 {round_no} 轮  {BALLS[name]}  第 {route.cell} 格"
            def departure(rate):
                self._check_time()
                latest = self.camera()
                _camera_ready(latest)
                latest = _grid_view(latest)
                cost = estimate(route.plan,self.profiles[name],self.outbound_speed,
                                self.return_speed,self.grip_speed,rate=rate)
                if (latest.locked or latest.issues or not route.covers_scene(latest)
                        or not all(b.stable for b in latest.balls.values())
                        or monotonic()+cost.lift > self.deadline):
                    raise ChangedBeforeDeparture
                self._departure_target = visible(latest,name,allow_contact=route.crowded)
                _check_drop(self.session,self.home,latest.balls,name)
                if route.crowded or near_first:
                    self._finish_ahead()
                    hand.service_prediction = None
                    self.report(f"先抓{BALLS[name]}，放球后重新识别")
                    if route.crowded and self.log is not None:
                        self.log.event("邻球过近",f"先抓{BALLS[name]}，估计间隙 {route.gap:.2f} mm，放球后重算")
                    return
                self._tried = frozenset(tried)
                self._start_ahead(pool,latest,name,book,arm)
                if self.ahead is not None:
                    hand.service_prediction = arm.service_prediction
            self._departure_target = scene.balls[name]
            arm.before_departure = departure
            try:
                result = self._execute_pick(arm,hand,route.plan,name,scene.balls[name],tag)
            except ChangedBeforeDeparture:
                self._finish_ahead()
                hand.service_prediction = None
                continue
            finally:
                arm.before_departure = None
            attempts += 1
            tried.add(name)
            if isinstance(result,UnconfirmedReturn):
                uncertain += 1
                if self.log is not None:
                    self.log.event("未确认抓稳回位完成",str(result))
            released = True
            if route.crowded or near_first:
                # 包括未确认抓稳的回程。即使球位变动不足 2 mm，也不用旧路线和失败记录。
                book = {}
                self.report("已松手，重新识别球位并规划")
                if self.log is not None:
                    self.log.event("放球后重算","清除旧路线，等待松手后的连续稳定画面")
            # 必须用松手完成后的新帧，避免把放球过程中尚未移走的球当作下一轮现场。
            since = monotonic()
            if self.log is not None:
                self.log.select_ball(round_no,"",None)
        self._step("结束自动抓取")
        return (f"九宫格内未再检测到球，完成 {round_no} 轮、{attempts} 次抓放。"
                f"其中 {uncertain} 次未确认抓稳。")
