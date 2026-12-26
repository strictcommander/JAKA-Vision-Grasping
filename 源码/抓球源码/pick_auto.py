"""自动抓球。只有自动按钮启动的任务可以使用预检路线发起动作。"""

from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass, replace
from math import dist
from time import monotonic

from arm_motion import Arm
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
    for name in names:
        visible(scene, name)
    return names


@dataclass(frozen=True)
class Route:
    center: tuple
    plan: object
    path: object
    cell: int | None = None

    def covers(self, target):
        # 始终与生成路径时的球心比较，避免小幅位移逐帧累积。
        return ((self.cell is None or self.cell == target.cell) and
                dist(self.center, target.table_xy) < MAX_DRIFT_MM)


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


class Automatic(Task):
    def _at_home(self, arm):
        if not at_home(arm.read(), self.home):
            raise ValueError("请先回到初始位置，再自动抓取。")

    def _route(self, arm, scene, name, routes):
        target = scene.balls[name]
        route = routes.get(name)
        _check_drop(self.session, self.home, scene.balls, name)
        if route and route.covers(target) and arm.route_valid(route.path):
            return route
        self._step("规划抓取路径", f"{BALLS[name]}  第 {target.cell} 格")
        self.report(f"预检{BALLS[name]}第 {target.cell} 格的往返路径")
        plan = plan_route(arm, self.session, self.home, self.profiles, name, target, scene,
                          speed=self.outbound_speed, return_speed=self.return_speed, offsets=self.offsets)
        route = Route(tuple(target.table_xy), plan, arm.take_route(), target.cell)
        routes[name] = route
        return route

    def prepare(self, scene, previous):
        """待机预检只读位姿和计算逆解，不连接灵巧手，不设置机械臂运行模式。"""
        self.check()
        names = available(scene)
        routes = dict(previous)
        with Arm(self.home, self.stop, speed=self.outbound_speed, connection=self.connection) as arm:
            self._at_home(arm)
            for name in names:
                if self.standby:
                    with self.standby.timed("路径预检 · " + BALLS[name]) as note:
                        item = self._route(arm, scene, name, routes)
                        note.append(f"第 {item.cell} 格，" + ("复用" if previous.get(name) is item else "新规划"))
                else:
                    self._route(arm, scene, name, routes)
        return routes

    def automatic(self, routes, preparing=None):
        return self._run(self._automatic, routes, preparing)

    def _automatic(self, routes, preparing):
        if preparing is not None:
            self._step("等待三球预检")
            routes.update(preparing.result())
        self._step("核对初始位和球位")
        self.check()
        scene, names = self.inspect(lambda live: (live, available(live)))
        if not names:
            raise ValueError("九宫格内没有稳定识别的球。")
        self._step("复核机械臂预连接" if self.standby else "连接机械臂")
        with Arm(self.home, self.stop, speed=self.outbound_speed, connection=self.connection) as arm:
            # 进入会话时刚完成整套停稳、位姿、关节和正解检查，直接验这次实测起点。
            if not at_home(arm.origin(), self.home):
                raise ValueError("请先回到初始位置，再自动抓取。")
            self._verify_connection(arm)
            self._step("复核已规划路径")
            for name in names:
                self._route(arm, scene, name, routes)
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
            hand = connect(self.profiles[names[0]], self.stop, speed=self.grip_speed,
                           close_max_lead=self.offsets[names[0]].close_max_lead,
                           on_pause=pause, on_resume=resume)
            if self.log is not None:
                hand.trace = self.log.hand_event
            try:
                with hand, ThreadPoolExecutor(max_workers=1, thread_name_prefix="只读状态") as reader:
                    self.reader = reader
                    self._step("张开前检查")
                    self._at_home(arm)
                    self._step("张开三指")
                    arm.read_mode_while_opening(reader)
                    hand.open()
                    arm.wait_hand()
                    return self._rounds(arm, hand, routes, names)
            except InterruptedError as exc:
                if hand.error and not hand.error.startswith("已请求停止"):
                    raise RuntimeError(hand.error) from exc
                raise

    def _release(self, arm, hand):
        if self.more_in_round:
            arm.read_mode_while_opening(self.reader)
        hand.release()

    def _target(self, name, since):
        # 回到初始位后，松手期间持续识别下一球。已稳定的目标不用再等整个观察窗口。
        board = BoardCheck(since)
        def acquire(scene):
            _camera_ready(scene)
            scene = _grid_view(scene)
            if scene.at < since or scene.locked or scene.issues:
                raise PendingFrame("等待回位后的球位。")
            if name in in_grid(scene):
                return scene, visible(scene, name)
            board(scene)
            return scene, None
        return self.inspect(acquire)

    def _rounds(self, arm, hand, routes, names):
        attempts = uncertain = 0
        round_no = 1
        since = 0.
        profile = names[0]
        while names:
            for index, name in enumerate(names):
                self.more_in_round = index + 1 < len(names)
                self.check()
                self._step("核对下一球", f"第 {round_no} 轮  {BALLS[name]}")
                if self.log is not None:
                    self.log.select_ball(round_no, BALLS[name], None)
                if attempts or name != profile:
                    self._step("切换抓取参数", BALLS[name])
                    hand.next_ball(self.profiles[name], close_max_lead=self.offsets[name].close_max_lead)
                    arm.wait_hand()
                    profile = name
                arm.set_speed(self.outbound_speed)
                self._step("核对球位和路线", BALLS[name])
                while True:
                    self.check()
                    scene, target = self._target(name, since)
                    if target is None:
                        self.report(f"{BALLS[name]}已不在格内，本轮跳过")
                        break
                    if self.log is not None:
                        self.log.select_ball(round_no, BALLS[name], target.cell)
                    route = self._route(arm, scene, name, routes)
                    self._step("出发前复核", f"{BALLS[name]}  第 {target.cell} 格")
                    arm.wait_hand()
                    self.check()
                    def verify():
                        nonlocal target
                        latest, target = self._target(name, since)
                        if target is None or not route.covers(target):
                            return False
                        _check_drop(self.session, self.home, latest.balls, name)
                        self.check()
                        return True
                    if not arm.use_route(route.path, verify=verify):
                        if target is None:
                            break
                        continue
                    tag = f"第 {round_no} 轮  {BALLS[name]}  第 {target.cell} 格"
                    result = self._execute_pick(arm, hand, route.plan, name, target, tag)
                    attempts += 1
                    if isinstance(result, UnconfirmedReturn):
                        # 到这里已经核实回位并松手。切换球种前记录本轮、本格的原因与结果。
                        uncertain += 1
                        if self.log is not None:
                            self.log.event("未确认抓稳回位完成", str(result))
                    since = self.release_started
                    break
            self.check()
            self._step("复查九宫格", f"第 {round_no} 轮结束")
            if self.log is not None:
                self.log.select_ball(round_no, "", None)
            self.report(f"第 {round_no} 轮结束，复查九宫格")
            _, names = self.inspect(BoardCheck(monotonic()))
            round_no += 1
        self._step("结束自动抓取")
        return (f"九宫格内未再检测到球，完成 {round_no-1} 轮、{attempts} 次抓放。"
                f"其中 {uncertain} 次未确认抓稳。")
