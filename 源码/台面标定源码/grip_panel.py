"""手动加载面板。球种和高度在一次试验内锁定。"""

import multiprocessing as mp
from time import monotonic
import tkinter as tk
from tkinter import messagebox

from grip_history import load_grips, save_grip
from hand import BLOCKED, CANCEL, DRIVE_MAX, INSPECT, PAUSE, RUN, STOP, ZERO_DEG, at_zero, run_trial
from heights import BALLS

WHITE, INK, DIM = "#ffffff", "#162239", "#586981"
BLUE, GREEN, RED = "#2456e7", "#008366", "#bc362e"


def triple(values):
    return " / ".join(f"{v:g}" for v in values)


class GripPanel:
    def __init__(self, app, parent):
        self.app = app
        self.process = self.ball = self.result = None
        self.homing = self.homed = False
        self.grips = {}
        p = app.p
        box = tk.Frame(parent, bg=WHITE)
        box.pack(side="bottom", fill="x", pady=(0, p(16)))
        bar = tk.Frame(box, bg=WHITE)
        bar.pack(fill="x", padx=p(13), pady=(p(11), p(8)))
        app.text(bar, "三指加载", 16, INK, True).pack(side="left", padx=(0, p(12)))

        def button(title, action, color=BLUE, bg="#eaf0ff"):
            return tk.Button(bar, text=title, command=action, fg=color, bg=bg,
                             activebackground="#d5e2ff", activeforeground=INK,
                             disabledforeground="#8d9aad", relief="flat", bd=0, cursor="hand2",
                             font=app.font(14, True), padx=p(10), pady=p(6), state="disabled")

        self.choices = {}
        for key, name in BALLS.items():
            btn = button(name, lambda selected=key: self.select(selected), INK, "#eef2f7")
            btn.pack(side="left", padx=(0, p(4)))
            self.choices[key] = btn
        self.end = button("停止加载", lambda: self.switch(STOP), RED, "#ffebe7")
        self.resume = button("继续加载", lambda: self.switch(RUN))
        self.pause = button("暂停加载", lambda: self.switch(PAUSE))
        self.start = button("开始加载", self.begin)
        self.home = button("三指归零", lambda: self.begin(homing=True))
        for btn in (self.start, self.resume, self.home):
            btn.config(takefocus=False)
            for sequence in ("<Key-space>", "<Return>", "<<Invoke>>"):
                btn.bind(sequence, lambda event: "break")
        self.check = button("检测连接", lambda: self.begin(inspect=True), DIM, WHITE)
        for btn in (self.end, self.resume, self.pause, self.start, self.home, self.check):
            btn.pack(side="right", padx=(p(5), 0))
        self.note = app.text(box, "", 13, DIM, anchor="w")
        self.note.pack(fill="x", padx=p(14), pady=(0, p(10)))
        self.buttons = (*self.choices.values(), self.check, self.home, self.start, self.pause, self.resume, self.end)

    @property
    def busy(self):
        return self.process is not None

    def refresh(self):
        if self.busy:
            return
        self.homed = False
        try:
            self.grips = load_grips(self.app.results)
        except (ValueError, OSError) as exc:
            self.grips = None
            self.note.config(text=f"力度记录读取失败，{exc}", fg=RED)
        self.select(self.ball)

    def ready(self):
        a = self.app
        return (a.plane is not None and a.saved is not None and a.job is None
                and a.height_job is None and a.heights is not None
                and self.grips is not None and not a.closing)

    def states(self):
        mode = self.control.value if self.busy else None
        ready = self.ready() and not self.busy
        for key, btn in self.choices.items():
            btn.config(state="normal" if ready and key in self.app.heights else "disabled",
                       bg=BLUE if self.ball == key else "#eef2f7",
                       fg=WHITE if self.ball == key else INK, disabledforeground=WHITE if self.ball == key else DIM)
        selected = ready and self.ball in self.app.heights
        allowed = {self.check: not self.busy and self.app.height_job is None and self.app.job is None,
                   self.home: selected, self.start: selected and self.homed,
                   self.pause: mode == RUN, self.resume: mode == PAUSE,
                   self.end: mode in (RUN, PAUSE, BLOCKED)}
        for btn, enabled in allowed.items():
            btn.config(state="normal" if enabled else "disabled")
        for btn in (self.home, self.start):
            active = selected and btn == (self.start if self.homed else self.home)
            btn.config(bg=BLUE if active else "#eaf0ff", fg=WHITE if active else BLUE)
        action = "归零" if self.busy and self.homing else "加载"
        self.pause.config(text="暂停" + action)
        self.resume.config(text="继续" + action)
        self.end.config(text="停止" + action)

    def select(self, key):
        if self.busy:
            return
        if key != self.ball:
            self.homed = False
        self.ball = key
        self.states()
        if self.grips is None:
            return
        if not self.ready():
            self.note.config(text="载入标定后，选择已记录高度的球种。", fg=DIM)
            return
        if key not in self.app.heights:
            self.note.config(text="选择球种 → 空手归零 → 放好球并移开双手 → 开始加载。", fg=DIM)
            return
        height = self.app.heights[key]
        text = f"{BALLS[key]}   Z {height['z_mm']:.3f} mm    "
        old = self.grips.get(key)
        # 高度与力度分别读取最新记录，标定批次和记录时间只用于追溯。
        if old and any(old["height"][k] != height[k] for k in ("current_tool_id", "current_user_id")):
            text += "力度记录的工具或用户坐标系不同，请重新加载。"
        elif old:
            text += f"上次设定 {old['drive_setting']}    三指角度 {triple(old['angles_deg'])}°    电流 {triple(old['currents_ma'])} mA"
        else:
            text += f"力矩设定上限 {DRIVE_MAX[key]}。"
        text += "    已归零，放好球并移开双手再加载。" if self.homed else "    请先空手归零，归零会张开手指。"
        self.note.config(text=text, fg=INK)

    def begin(self, inspect=False, homing=False):
        a = self.app
        if self.busy or a.closing or a.job is not None or a.height_job is not None:
            return
        if not inspect and (not self.ready() or self.ball not in a.heights or a.worker.done()
                            or not (homing or self.homed)):
            return
        self.height = None if inspect else a.heights[self.ball].copy()
        # 归零只对当前球种的下一次加载有效，开始试验即消耗。
        self.homed = False
        self.homing = homing
        # 只有界面写这两个共享值。设备调用卡住时，暂停和停止仍可立即生效。
        self.control = mp.RawValue("i", INSPECT if inspect else RUN)
        self.pulse = mp.RawValue("d", monotonic())
        self.result = None
        self.reader, writer = mp.Pipe(duplex=False)
        proc = mp.Process(target=run_trial, args=(self.ball or "baseball", self.control, self.pulse, writer, homing))
        try:
            proc.start()
        except Exception as exc:
            self.reader.close()
            self.states()
            self.note.config(text=f"无法启动灵巧手，{exc}", fg=RED)
            return
        finally:
            writer.close()
        self.process = proc
        if inspect:
            text = "正在检测连接，不发送运动指令。"
        elif homing:
            text = f"正在归零，目标 {triple(ZERO_DEG)}°。停稳后再放球。"
        else:
            text = f"{BALLS[self.ball]} · 正在复查零位，检测通过后开始收紧。"
        self.note.config(text=text, fg=BLUE)
        a.go.config(state="disabled")
        a.reuse.config(state="disabled")
        a.height_state()
        self.states()

    def switch(self, action):
        if not self.busy:
            return
        mode = self.control.value
        if (mode, action) not in ((RUN, PAUSE), (PAUSE, RUN), (RUN, STOP),
                                  (PAUSE, STOP), (BLOCKED, STOP)):
            return
        self.control.value = action
        text = {RUN: "继续归零…" if self.homing else "继续加载…", PAUSE: "已暂停，不再发送动作指令。",
                STOP: "正在停止归零…" if self.homing else "已停止，正在读取反馈…"}[action]
        self.note.config(text=text, fg=BLUE)
        self.states()

    def poll(self):
        if not self.busy:
            return
        self.pulse.value = monotonic()
        # 退出状态先取，保证进程最后一次发送的结果也会被读完。
        exited = not self.process.is_alive()
        try:
            while self.reader.poll():
                kind, value = self.reader.recv()
                if kind != "feedback":
                    self.result = (kind, value)
                    break
                sample, setting, steps, reason = value
                mode = self.control.value
                if mode in (STOP, CANCEL):
                    continue
                if reason:
                    self.control.value = mode = BLOCKED
                label = {RUN: "归零中" if self.homing else "加载中", PAUSE: "已暂停", BLOCKED: reason + "，已暂停"}[mode]
                if mode == BLOCKED:
                    self.states()
                info = f"目标 {triple(ZERO_DEG)}°" if self.homing else f"设定 {setting}"
                text = (f"{BALLS[self.ball]} · {label}    {info}    "
                        f"三指角度 {triple(sample['angles_deg'])}°    电流 {triple(sample['currents_ma'])} mA")
                self.note.config(text=text, fg=BLUE if mode == RUN else "#985000")
        except (EOFError, OSError):
            pass
        if exited:
            self.finish()

    def finish(self):
        self.process.join()
        code = self.process.exitcode
        self.process.close()
        self.process = None
        self.reader.close()
        kind, value = self.result or ("error", f"控制进程退出，代码 {code}。")
        self.homed = (code == 0 and self.homing and kind == "homed"
                      and self.control.value == RUN and at_zero(value))
        self.app.height_state()
        if code != 0 or kind == "error":
            reason = str(value) if kind == "error" else f"控制进程退出，代码 {code}。"
            self.note.config(text=f"已中止，未保存。{reason}", fg=RED)
        elif self.homed:
            self.note.config(text=f"已归零    实测 {triple(value['angles_deg'])}°    放好球，移开双手后点“开始加载”。", fg=GREEN)
        elif self.homing:
            self.note.config(text="归零已停止，未保存。加载前请重新归零。", fg=DIM)
        elif kind == "inspection":
            self.note.config(text=f"连接正常    三指角度 {triple(value['angles_deg'])}°    "
                             f"电流 {triple(value['currents_ma'])} mA    只读检测完成", fg=GREEN)
        elif kind == "saved" and self.control.value == STOP:
            try:
                data = save_grip(self.app.results, self.ball, self.height, value)
                self.grips[self.ball] = data
            except (ValueError, OSError) as exc:
                self.note.config(text="已停止，保存失败。", fg=RED)
                messagebox.showerror("保存力度失败", str(exc), parent=self.app.root)
                return
            self.note.config(text=f"{BALLS[self.ball]}已保存    设定 {data['drive_setting']}    "
                             f"角度 {triple(data['angles_deg'])}°    电流 {triple(data['currents_ma'])} mA", fg=GREEN)
        else:
            self.note.config(text="已取消，未保存。", fg=DIM)

    def cancel(self):
        if self.busy:
            self.control.value = CANCEL
            self.states()
