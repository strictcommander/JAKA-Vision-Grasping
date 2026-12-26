"""自动抓球。只有自动按钮启动的任务可以使用预检路线发起动作。"""

from collections.abc import Mapping
from concurrent.futures import ThreadPoolExecutor, wait
from dataclasses import dataclass, replace
from math import dist
from time import monotonic
from types import MappingProxyType

from arm_motion import Arm, Unreachable
from pick_clearance import Blocked
from pick_score import ROUND_SECONDS, choose, drop_distance, estimate
from ball_vision import MAX_DRIFT_MM, MAX_GAP_S, MIN_FRAMES, MIN_SPAN_S
from grip_motion import Gripper
from pick_task import (BALLS, PendingFrame, Task, UnconfirmedReturn, _camera_ready,
                       _check_drop, _fresh, at_home, plan_route, visible)


ORDER = ("baseball", "tennis", "pingpong")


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
            all(cell == scene.balls[name].cell and dist(xy,scene.balls[name].table_xy) < MAX_DRIFT_MM
                for name,(cell,xy) in positions.items()))


@dataclass(frozen=True)
class Route:
    name: str
    positions: Mapping
    plan: object
    path: object

    @classmethod
    def from_scene(cls, scene, name, plan, path):
        return cls(name, scene_positions(scene), plan, path)

    @property
    def center(self):
        return self.positions[self.name][1]

    @property
    def cell(self):
        return self.positions[self.name][0]

    def covers_scene(self, scene):
        return same_positions(self.positions, scene)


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

    def matches(self, arm, scene):
        # 只允许已经按该组合重新预检过的球消失，格外的障碍也要逐个核对。
        left = frozenset(in_grid(scene))
        expected = {k:v for k,v in self.positions.items() if v[0] is None or k in left}
        return (same_positions(expected,scene)
                and all(arm.route_valid(r.path) for r in self.paths.values())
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
            self.arm.preflight(key,home_end=home_end)
            self.checked[key] = self.arm.take_route()
        self.path = self.checked[key]


class ChangedBeforeDeparture(Exception):
    """尚未发令，目标位置或剩余时间已改变。"""


class TimeUp(Exception):
    """只在尚未出发时结束选序，已经开始的抓放继续遵守原有保护。"""


class Automatic(Task):
    deadline = None

    def _check_time(self):
        if self.stop.is_set():
            raise InterruptedError("已请求停止。")
        if self.deadline is not None and monotonic() >= self.deadline:
            raise TimeUp

    def _at_home(self, arm):
        if not at_home(arm.read(), self.home):
            raise ValueError("请先回到初始位置，再自动抓取。")

    def _forecast(self, arm, scene, previous):
        speeds = self.outbound_speed,self.return_speed
        if isinstance(previous,Forecast) and previous.speeds == speeds and previous.matches(arm,scene):
            return previous
        book = Forecast(scene,speeds)
        checks = Checks(arm,self)
        initial = frozenset(in_grid(scene))
        pending = [initial]
        done = set()
        while pending:
            left = pending.pop()
            if not left or left in done:
                continue
            done.add(left)
            view = replace(scene,balls={k:b for k,b in scene.balls.items() if not b.inside or k in left})
            for name in in_grid(view):
                self._check_time()
                key = left,name
                try:
                    target = visible(view,name,now=view.at)
                    plan = plan_route(checks, self.session, self.home, self.profiles, name, target, view,
                                      speed=self.outbound_speed,return_speed=self.return_speed,offsets=self.offsets)
                except (Blocked,Unreachable) as exc:
                    book.failures[key] = str(exc)
                    continue
                item = Route.from_scene(view,name,plan,checks.path)
                book.paths[key] = item
                if left == initial:
                    book[name] = item
                pending.append(left-{name})
        if not book and initial:
            raise Blocked("没有可抓路线。" + " ".join(dict.fromkeys(book.failures.values())))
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
            self._step("等待三球预检")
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
        with Arm(self.home, self.stop, speed=self.outbound_speed, connection=self.connection) as arm:
            # 进入会话时刚完成整套停稳、位姿、关节和正解检查，直接验这次实测起点。
            if not at_home(arm.origin(), self.home):
                raise ValueError("请先回到初始位置，再自动抓取。")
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
                with hand, ThreadPoolExecutor(max_workers=1, thread_name_prefix="只读状态") as reader:
                    self.reader = reader
                    self._step("张开前检查")
                    self._at_home(arm)
                    self._step("张开三指")
                    mode = arm.read_mode_while_opening(reader)
                    hand.open()
                    mode.result()
                    arm.wait_hand()
                    return self._rounds(arm,hand,names,book,order[0])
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
        # 回到初始位后，松手期间持续识别下一球。已稳定的目标不用再等整个观察窗口。
        board = BoardCheck(since)
        def acquire(scene):
            _camera_ready(scene)
            scene = _grid_view(scene)
            if scene.at < since or scene.locked or scene.issues:
                raise PendingFrame("等待回位后的球位。")
            if route.name in in_grid(scene):
                return scene, visible(scene,route.name) if route.covers_scene(scene) else None
            board(scene)
            return scene, None
        return self.inspect(acquire)

    def _rounds(self, arm, hand, names, book, profile):
        attempts = uncertain = 0
        round_no = 1
        tried = set()
        since = 0.
        released = False
        while names:
            self.check()
            self._check_time()
            self._step("复查九宫格", f"第 {round_no} 轮")
            scene,names = self.inspect(BoardCheck(since))
            if not names:
                break
            if tried.issuperset(names):
                tried.clear()
                round_no += 1
            book = self._forecast(arm,scene,book)
            order = self._selection(arm,book,names,tried)
            if not order:
                reasons = [book.failures[(frozenset(names),n)] for n in names
                           if (frozenset(names),n) in book.failures]
                why = " ".join(reasons) if len(reasons)==len(names) else "剩余时间预计不够再提起一球。"
                return UnconfirmedReturn(f"已完成 {attempts} 次抓放，{uncertain} 次未确认抓稳。{why}")
            name = order[0]
            self.more_in_round = len(order)>1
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
                visible(latest,name)
                _check_drop(self.session,self.home,latest.balls,name)
            arm.before_departure = departure
            try:
                result = self._execute_pick(arm,hand,route.plan,name,scene.balls[name],tag)
            except ChangedBeforeDeparture:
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
            since = self.release_started
            if self.log is not None:
                self.log.select_ball(round_no,"",None)
        self._step("结束自动抓取")
        return (f"九宫格内未再检测到球，完成 {round_no} 轮、{attempts} 次抓放。"
                f"其中 {uncertain} 次未确认抓稳。")
