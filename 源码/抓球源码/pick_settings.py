"""抓球调速面板。速度和加速度一起保存，不修改标定和三指记录。"""

import json
from pathlib import Path
import re
from tempfile import NamedTemporaryFile
import tkinter as tk
from tkinter import messagebox
from typing import NamedTuple

import arm_motion as arm
from grip_motion import MIN_CLOSE_SPEED, MAX_CLOSE_SPEED
from pick_glass import BLUE, GREEN, RED, MUTED, GlassScale, check


FILENAME = "抓球运行参数.json"


class Field(NamedTuple):
    name: str
    title: str
    low: float
    high: float
    unit: str
    default: float
    step: float = 1.

    @property
    def span(self):
        return f"{self.low:g}–{self.high:g}"

    def check(self, value):
        if (type(value) not in (int, float) or not self.low <= value <= self.high
                or round(value, 1 if self.step == .1 else 0) != value):
            raise ValueError(f"{self.title}须在 {self.span} {self.unit} 内，步长 {self.step:g}。")

    def parse(self, text):
        pattern = r"(?:[0-9]+(?:\.[0-9]?)?|\.[0-9])" if self.step == .1 else r"[0-9]+"
        if not re.fullmatch(pattern, text.strip()):
            raise ValueError("最多一位小数" if self.step == .1 else "请输入整数")
        value = float(text)
        if not self.low <= value <= self.high:
            raise ValueError(f"范围 {self.span}")
        return value


_BASE = arm.MotionSpeed()
SPEEDS = (
    Field("out_linear", "去程末端", arm.MIN_SPEED, arm.HORIZONTAL, "mm/s", _BASE.linear),
    Field("out_wrist", "去程转腕", arm.MIN_WRIST, arm.MAX_WRIST, "°/s", _BASE.wrist),
    Field("back_linear", "回程末端", arm.MIN_SPEED, arm.HORIZONTAL, "mm/s", _BASE.linear),
    Field("back_wrist", "回程转腕", arm.MIN_WRIST, arm.MAX_WRIST, "°/s", _BASE.wrist),
    Field("down", "下降速度", arm.MIN_SPEED, arm.MAX_VERTICAL, "mm/s", _BASE.down),
    Field("up", "上升速度", arm.MIN_SPEED, arm.MAX_VERTICAL, "mm/s", _BASE.up),
    Field("fingers", "三指收紧", MIN_CLOSE_SPEED, MAX_CLOSE_SPEED, "°/s", 2., .1),
)
ACCELS = (
    Field("out_linear_accel", "去程末端", arm.MIN_LINEAR_ACCEL, arm.MAX_LINEAR_ACCEL, "mm/s²", _BASE.linear_accel),
    Field("out_wrist_accel", "去程转腕", arm.MIN_WRIST_ACCEL, arm.MAX_WRIST_ACCEL, "°/s²", _BASE.wrist_accel),
    Field("back_linear_accel", "回程末端", arm.MIN_LINEAR_ACCEL, arm.MAX_LINEAR_ACCEL, "mm/s²", _BASE.linear_accel),
    Field("back_wrist_accel", "回程转腕", arm.MIN_WRIST_ACCEL, arm.MAX_WRIST_ACCEL, "°/s²", _BASE.wrist_accel),
    Field("down_accel", "下降加速", arm.MIN_VERTICAL_ACCEL, arm.MAX_VERTICAL_ACCEL, "mm/s²", _BASE.down_accel),
    Field("up_accel", "上升加速", arm.MIN_VERTICAL_ACCEL, arm.MAX_VERTICAL_ACCEL, "mm/s²", _BASE.up_accel),
)
FIELDS = SPEEDS + ACCELS


def _check(values):
    if not isinstance(values, dict) or set(values) != {field.name for field in FIELDS}:
        raise ValueError("需包含完整的速度和加速度设置。")
    for field in FIELDS:
        field.check(values[field.name])
    return values


def load_settings(directory):
    try:
        raw = (Path(directory) / FILENAME).read_text(encoding="utf-8")
    except FileNotFoundError:
        return {field.name: field.default for field in FIELDS}
    return _check(json.loads(raw))


def save_settings(directory, values):
    path = Path(directory) / FILENAME
    text = json.dumps(_check(values), indent=2, allow_nan=False)
    temp = NamedTemporaryFile(dir=path.parent, prefix=".抓球运行参数-", delete=False,
                              mode="w", encoding="utf-8")
    pending = Path(temp.name)
    try:
        with temp:
            temp.write(text)
        pending.replace(path)
    finally:
        pending.unlink(missing_ok=True)


class _Row:
    def __init__(self, panel, field, index):
        ui, frame, p = panel.ui, panel.frame, panel.ui.p
        self.panel, self.field = panel, field
        self.value = tk.DoubleVar(frame, field.default)
        self.text = tk.StringVar(frame, f"{field.default:g}")
        setattr(ui, field.name, self.value)
        self.syncing = False
        self.error = ""
        self.title = ui.label(frame, field.title, 13, bold=True, padx=0, pady=0)
        self.span = ui.label(frame, field.span, 12, MUTED, padx=0, pady=0)
        self.scale = GlassScale(frame, p, self.value,
            from_=field.low, to=field.high, resolution=field.step)
        self.entry = tk.Entry(frame, textvariable=self.text, width=5, justify="center",
            font=("Microsoft YaHei UI", -p(13), "bold"), bd=0, fg=BLUE, bg="#f4f7fe",
            disabledforeground=MUTED, disabledbackground="#eef2f7",
            highlightthickness=0)
        self.unit = ui.label(frame, field.unit, 12, MUTED, padx=0, pady=0)
        self.widgets = (self.title, self.span, self.scale, self.entry, self.unit)
        for col, widget in enumerate(self.widgets):
            widget.grid(row=index+1, column=col, sticky="ew" if col in (2, 3) else "w",
                        padx=(0 if col == 0 else p(6), 0), pady=(1 if p(13) > 9 else 0, 0))
        self.text.trace_add("write", self._typed)
        self.value.trace_add("write", self._slid)
        self.entry.bind("<FocusOut>", self._format)
        self.entry.bind("<Return>", self._format)

    def _format(self, event):
        if not self.error:
            formatted = f"{self.value.get():g}"
            if formatted != self.text.get():
                self.text.set(formatted)

    def _typed(self, *_):
        if self.syncing:
            return
        # 输入中的空串、越界值保留给用户修正，不能让滑块自动截断后执行。
        try:
            number = self.field.parse(self.text.get())
        except ValueError as exc:
            self.error = str(exc)
        else:
            self.error = ""
            self.syncing = True
            try:
                self.value.set(number)
            finally:
                self.syncing = False
        self.panel.changed(self)

    def _slid(self, *_):
        if self.syncing:
            return
        self.syncing = True
        try:
            self.text.set(f"{self.value.get():g}")
            self.error = ""
        finally:
            self.syncing = False
        self.panel.changed(self)


class _Settings:
    def __init__(self, ui, parent):
        self.ui = ui
        p = ui.p
        self.enabled = True
        self.saved = None
        self.frame = frame = tk.Frame(parent, bg=parent["bg"])
        frame.pack(fill="both", expand=True, pady=p(2))
        for index in range(1, len(SPEEDS)+1):
            frame.rowconfigure(index, weight=1)
        frame.columnconfigure(2, weight=1)
        frame.columnconfigure(3, minsize=p(53))
        frame.columnconfigure(4, minsize=p(49))
        header = tk.Frame(frame, bg=frame["bg"])
        header.grid(row=0, column=0, columnspan=5, sticky="ew", pady=(0,p(2)))
        self.accel = tk.BooleanVar(frame, False)
        self.toggle = check(header, p, "调节加速度", self.accel, self.display)
        self.toggle.pack(side="left")
        self.save_btn = ui.button(header, "保存为默认值", self.save, size=13, padx=10, pady=4)
        self.save_btn.pack(side="right")
        self.status = ui.label(header, "", 12, MUTED, width=1, padx=0, pady=0)
        self.status.configure(anchor="center")
        self.status.pack(side="left", fill="x", expand=True)
        self.rows = {f.name: _Row(self, f, i) for group in (SPEEDS, ACCELS)
                     for i, f in enumerate(group)}
        self.load(initial=True)

    @property
    def valid(self):
        return self.saved is not None and not any(row.error for row in self.rows.values())

    def values(self):
        if not self.valid:
            raise ValueError("请核对速度和加速度设置。")
        return _check({name: row.value.get() for name, row in self.rows.items()})

    def load(self, initial=False):
        try:
            values = load_settings(self.ui.directory)
        except (OSError, ValueError) as exc:
            self.saved = None
            for row in self.rows.values():
                row.text.set("")
            self.save_btn.configure(text="重读运行参数", command=self.load)
            self.status.configure(text="运行参数读取失败", fg=RED)
            self.display()
            if not initial:
                messagebox.showerror("读取失败", f"请检查 {FILENAME}。\n{exc}", parent=self.ui.root)
            return
        for key, value in values.items():
            self.rows[key].value.set(value)
        self.saved = values
        self.save_btn.configure(text="保存为默认值", command=self.save)
        self.display()

    def save(self):
        if not self.enabled or not self.valid:
            return
        try:
            current = self.values()
            if load_settings(self.ui.directory) != self.saved:
                raise ValueError("运行参数文件已被修改，请重新打开软件再保存。")
            save_settings(self.ui.directory, current)
        except (ValueError, OSError) as exc:
            self.status.configure(text="保存失败", fg=RED)
            messagebox.showerror("保存运行参数失败", str(exc), parent=self.ui.root)
            return
        self.saved = current
        self.status.configure(text="两组均已保存", fg=GREEN)

    def display(self):
        group = ACCELS + (SPEEDS[-1],) if self.accel.get() else SPEEDS
        self.ui.scales = [self.rows[f.name].scale for f in group]
        for row in self.rows.values():
            for widget in row.widgets:
                if row.field in group:
                    widget.grid()
                else:
                    widget.grid_remove()
        self.rows["fingers"].span.configure(text="仅速度" if self.accel.get() else SPEEDS[-1].span)
        self._refresh()

    def changed(self, row):
        row.entry.configure(fg=RED if row.error else BLUE, bg="#ffddd9" if row.error else "#edf3ff")
        if self.saved is not None:
            self._feedback()

    def set_enabled(self, enabled):
        if self.enabled != enabled:
            self.enabled = enabled
            self._refresh()

    def _refresh(self):
        active = self.enabled and self.saved is not None
        for row in self.rows.values():
            editable = active and self.accel.get() == (row.field in ACCELS)
            row.scale.configure(state="normal" if editable else "disabled", bg=BLUE if editable else MUTED)
            row.entry.configure(state="normal" if editable else "disabled")
        self._feedback()

    def _feedback(self):
        valid = self.valid
        self.toggle.configure(state="normal" if self.enabled and valid else "disabled")
        self.save_btn.configure(state="normal" if self.enabled and (valid or self.saved is None) else "disabled")
        if self.saved is None:
            return
        if not valid:
            first = next(row for row in self.rows.values() if row.error)
            self.status.configure(text=f"{first.field.title} {first.error}", fg=RED)
        elif self.accel.get():
            self.status.configure(text="三指仅调速度", fg=MUTED)
        else:
            self.status.configure(text="同时保存两组", fg=MUTED)


def build_settings(ui, parent):
    return _Settings(ui, parent)


def settings_valid(ui):
    return ui.settings.valid


def settings_ready(ui, idle):
    ui.settings.set_enabled(idle)
    return settings_valid(ui)


def read_speeds(ui):
    """返回一次任务采用的去程、回程和三指速度。升降参数两程共用。"""
    values = ui.settings.values()

    def motion(prefix):
        return arm.MotionSpeed(values[prefix+"linear"], values[prefix+"wrist"], values["down"], values["up"],
                               values[prefix+"linear_accel"], values[prefix+"wrist_accel"],
                               values["down_accel"], values["up_accel"])
    return motion("out_"), motion("back_"), values["fingers"]
