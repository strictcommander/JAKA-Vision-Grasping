"""台面标定、三球识别、末端高度与三指加载试验。"""

if __name__ == "__main__":
    import multiprocessing
    multiprocessing.freeze_support()

import ctypes
import os
from pathlib import Path
import sys
import tkinter as tk
from tkinter import messagebox
from concurrent.futures import ThreadPoolExecutor
from threading import Event
from time import monotonic

import cv2 as cv
from PIL import Image, ImageTk

from heights import BALLS, load_heights, read_pose, save_height
from grip_panel import GripPanel
from hand import PAUSE
from calibration_files import boards
from plane import BoardError, SIZE, calibrate, draw_grid, load_result, save_result
from vision import CONFIDENCE, Detector, camera

HERE = Path(__file__).resolve().parent
FROZEN = getattr(sys, "frozen", False)
HOME = Path(sys.executable).parent if FROZEN else HERE.parent.parent
PAPER, BG = "#ffffff", "#f1f4f9"
INK, DIM, LINE = "#162239", "#586981", "#dee5ef"
BLUE, GREEN, RED = "#2456e7", "#008366", "#bc362e"


def reference(pose):
    return f"工具 {pose['current_tool_id']}  ·  用户坐标系 {pose['current_user_id']}"


class App:
    def __init__(self, root, model_path, results):
        self.root, self.results = root, results
        self.pool = ThreadPoolExecutor(max_workers=2)
        self.stop = Event()
        self.packet = self.raw = self.plane = self.job = None
        self.height_job = None
        self.height_buttons = {}
        self.height_values = {}
        self.saved = max(boards(results), default=None)
        self.frame_id = 0
        self.viewport = None
        self.closing = False
        self.enabled = tk.BooleanVar(value=False)
        self.scale = ctypes.windll.user32.GetDpiForSystem() / 96
        sw, sh = root.winfo_screenwidth(), root.winfo_screenheight()
        self.scale = min(self.scale, sw / 1200, sh / 735)
        p = self.p
        w = max(p(1100), min(round(sw * 0.89), p(1390)))
        h = max(p(610), min(round(sh * 0.86), p(361 + (w / self.scale - 332) * 9 / 16)))
        root.title("台面标定  ·  YOLO26")
        root.geometry(f"{w}x{h}+{(sw-w)//2}+{max(0, (sh-h)//2-p(26))}")
        root.minsize(p(1100), p(610))
        root.configure(bg=BG)
        root.iconbitmap(default=str(HERE / "app.ico"))
        root.protocol("WM_DELETE_WINDOW", self.close)
        self.layout()
        self.refresh_heights()
        root.bind("<Return>", self.enter)
        root.bind("<Escape>", lambda e: self.grip.switch(PAUSE))
        self.worker = self.pool.submit(self.stream, model_path)
        self.tick_id = root.after(20, self.tick)

    def p(self, n):
        return round(n * self.scale)

    def font(self, n, bold=False):
        return ("Microsoft YaHei UI", -self.p(n), "bold" if bold else "normal")

    def text(self, parent, text, size=14, color=INK, bold=False, **kw):
        return tk.Label(parent, text=text, font=self.font(size, bold),
                        bg=parent["bg"], fg=color, bd=0, padx=0, pady=0, **kw)

    def layout(self):
        p = self.p
        left = tk.Frame(self.root, bg=PAPER, width=p(280))
        left.pack(side="left", fill="y")
        left.pack_propagate(False)
        tk.Frame(self.root, bg=LINE, width=1).pack(side="left", fill="y")
        title = tk.Frame(left, bg=PAPER)
        title.pack(fill="x", padx=p(24), pady=(p(22), p(21)))
        mark = tk.Canvas(title, width=p(32), height=p(32), bg=PAPER, highlightthickness=0)
        mark.pack(side="left")
        for i in range(3):
            for j in range(3):
                if (i+j) % 2 == 0:
                    mark.create_rectangle(p(i*11), p(j*11), p(i*11+10), p(j*11+10),
                                          width=0, fill=BLUE if (i,j) != (0,2) else "#00b694")
        self.text(title, "台面标定", 22, INK, True).pack(side="left", padx=p(12))

        def rule():
            tk.Frame(left, bg=LINE, height=1).pack(fill="x", padx=p(24))

        def row(title, value):
            bar = tk.Frame(left, bg=PAPER)
            bar.pack(fill="x", padx=p(24), pady=p(6))
            self.text(bar, title, 14, DIM).pack(side="left")
            field = self.text(bar, value, 14, INK, True)
            field.pack(side="right")
            return field

        rule()
        self.text(left, "棋盘格", 16, INK, True).pack(anchor="w", padx=p(24), pady=(p(21), p(9)))
        row("内角点", "9 × 6")
        row("方格边长", "25 mm")
        row("坐标原点", "左下内角点")
        self.go = tk.Button(left, text="一键标定", font=self.font(17, True), fg=PAPER,
                            activeforeground=PAPER, bg=BLUE, activebackground="#1946c9",
                            disabledforeground="#d9dfff", cursor="hand2", state="disabled",
                            relief="flat", bd=0, highlightthickness=0, command=self.start)
        self.go.pack(fill="x", padx=p(24), ipady=p(10), pady=(p(19), p(12)))
        self.go.bind("<Enter>", lambda e: self.go.config(bg="#1946c9"))
        self.go.bind("<Leave>", lambda e: self.go.config(bg=BLUE))
        self.reuse = tk.Button(left, text="使用上次标定", font=self.font(14, True),
                               bg="#eaf0ff", fg=BLUE, activebackground="#dae5ff",
                               activeforeground=BLUE, relief="flat", bd=0, cursor="hand2",
                               state="disabled", command=self.restore)
        if self.saved:
            self.reuse.pack(fill="x", padx=p(24), ipady=p(4), pady=(0, p(10)))
        rule()
        line = tk.Frame(left, bg=PAPER)
        line.pack(fill="x", padx=p(24), pady=(p(20), p(10)))
        self.text(line, "标定结果", 16, INK, True).pack(side="left")
        self.status = self.text(line, "未标定", 13, DIM, True)
        self.status.pack(side="right")
        self.count = row("已检测角点", "—")
        self.rms = row("拟合均方根误差", "—")
        self.peak = row("最大拟合误差", "—")
        tip = ("相机、台面未动可沿用上次标定。\n重标成功会覆盖旧标定，\n需要重新对点。" if self.saved else
               "请将棋盘格横放在台面上，\n让全部内角点清晰可见。")
        self.hint = self.text(left, tip, 13, DIM,
                              justify="left", anchor="nw", wraplength=p(230))
        self.hint.pack(fill="x", padx=p(24), pady=(p(13), 0))
        self.files = tk.Button(left, text="打开标定结果目录  ↗", font=self.font(14, True),
                               activeforeground=BLUE, fg=BLUE, bg=PAPER, activebackground=BG,
                               bd=0, relief="flat", cursor="hand2", command=self.open_results)
        if self.results.is_dir():
            self.show_folder_link()

        right = tk.Frame(self.root, bg=BG)
        right.pack(side="left", fill="both", expand=True, padx=p(25))
        header = tk.Frame(right, bg=BG, height=p(74))
        header.pack(fill="x")
        header.pack_propagate(False)
        self.text(header, "实时识别", 19, INK, True).pack(side="left")
        self.text(header, f"YOLO26    置信度阈值 {CONFIDENCE:.0%}", 14, DIM, True).pack(side="left", padx=p(13))
        self.fps = self.text(header, "正在连接 FF-Camera", 14, DIM)
        self.fps.pack(side="right")
        self.dot = self.text(header, "●", 12, DIM)
        self.dot.pack(side="right", padx=p(8))
        self.grip = GripPanel(self, right)
        self.height_panel(right)
        footer = tk.Frame(right, bg=BG, height=p(65))
        footer.pack(fill="x", side="bottom")
        footer.pack_propagate(False)
        self.text(footer, "台面坐标", 14, INK, True).pack(side="left")
        self.coords = self.text(footer, "标定后移动鼠标查看", 14, DIM)
        self.coords.pack(side="left", padx=p(17))
        self.toggle = tk.Checkbutton(footer, text="显示原点和标定点", font=self.font(14), fg=INK,
                                     bg=BG, activebackground=BG, cursor="hand2", highlightthickness=0,
                                     state="disabled", variable=self.enabled)
        self.toggle.pack(side="right")
        self.view = tk.Canvas(right, bg="#101a2b", highlightthickness=0, bd=0)
        self.view.pack(fill="both", expand=True)
        self.item = self.view.create_image(0, 0, anchor="nw")
        self.note = self.view.create_text(0, 0, fill="#e1e9f6", font=self.font(16),
                                          width=p(500), text="正在加载模型和相机…", justify="center")
        self.view.bind("<Configure>", lambda e: self.view.coords(self.note, e.width/2, e.height/2))
        self.view.bind("<Motion>", self.motion)
        self.view.bind("<Leave>", lambda e: self.coords.config(
            text="移动鼠标查看" if self.plane else "标定后移动鼠标查看", fg=DIM))

    def height_panel(self, parent):
        p = self.p
        panel = tk.Frame(parent, bg=PAPER)
        panel.pack(fill="x", side="bottom", pady=(0, p(9)))
        header = tk.Frame(panel, bg=PAPER)
        header.pack(fill="x", padx=p(14), pady=(p(10), p(8)))
        self.text(header, "末端抓取高度 Z", 16, INK, True).pack(side="left")
        self.height_folder = tk.Button(header, text="打开高度记录  ↗", font=self.font(13, True),
                                       bg=PAPER, fg=BLUE, activebackground=BG, activeforeground=BLUE,
                                       cursor="hand2", relief="flat", bd=0, padx=0, pady=0,
                                       command=lambda: self.open_folder(self.results / "抓取高度"))
        self.height_folder.pack(side="right")
        self.height_note = self.text(header, "", 13, DIM, anchor="w", justify="left")
        self.height_note.pack(side="left", fill="x", expand=True, padx=p(16))
        row = tk.Frame(panel, bg=PAPER)
        row.pack(fill="x", pady=(0, p(13)))
        for col, (key, name) in enumerate(BALLS.items()):
            row.columnconfigure(col, weight=1, uniform="ball")
            cell = tk.Frame(row, bg=PAPER)
            cell.grid(row=0, column=col, sticky="ew")
            if col:
                tk.Frame(cell, bg=LINE, width=1).pack(side="left", fill="y", pady=p(3))
            button = tk.Button(cell, text=f"记录{name}高度", font=self.font(14, True),
                               fg=BLUE, bg="#eaf0ff", activeforeground=BLUE, activebackground="#dae5ff",
                               disabledforeground="#8996ab", bd=0, relief="flat", cursor="hand2",
                               padx=p(8), pady=p(8), state="disabled",
                               command=lambda ball=key: self.record_height(ball))
            button.pack(side="left", padx=(p(12), p(5)))
            value = self.text(cell, "未记录", 14, DIM, True)
            value.pack(side="left", fill="x", expand=True)
            self.height_buttons[key], self.height_values[key] = button, value

    def enter(self, event):
        if self.grip.busy or event.widget in self.grip.buttons:
            return "break"
        if event.widget in self.height_buttons.values():
            event.widget.invoke()
        else:
            self.start()
        return "break"

    def refresh_heights(self, message=""):
        try:
            self.heights = load_heights(self.results)
        except (ValueError, OSError) as exc:
            self.heights = None
            messagebox.showerror("高度记录读取失败", str(exc), parent=self.root)
        self.height_folder.config(state="normal" if (self.results / "抓取高度").is_dir() else "disabled")
        for key, label in self.height_values.items():
            if self.heights is None:
                label.config(text="读取失败", fg=RED)
            elif key in self.heights:
                label.config(text=f"{self.heights[key]['z_mm']:.3f} mm", fg=GREEN)
            else:
                label.config(text="未记录", fg=DIM)
        self.height_state(message)
        self.grip.refresh()

    def height_state(self, message=""):
        ready = (self.plane is not None and self.height_job is None
                 and self.heights is not None and not self.grip.busy)
        self.grip.states()
        for button in self.height_buttons.values():
            button.config(state="normal" if ready else "disabled")
        color = DIM
        if self.heights is None:
            message, color = "记录文件异常，请检查高度记录。", RED
        elif self.plane is None:
            message = "请先完成标定或使用上次标定。"
        elif self.height_job is not None:
            message, color = f"正在读取{BALLS[self.recording]}高度，请保持机械臂静止…", BLUE
        elif self.heights:
            frames = {reference(item) for item in self.heights.values()}
            if len(frames) > 1:
                message, color = "各球的工具或用户坐标系不同，请核对记录。", RED
            else:
                message = f"{message or '停稳后记录'}    {frames.pop()}"
                color = GREEN
        self.height_note.config(text=message or "手动调好高度，等机械臂停稳后点击对应按钮。", fg=color)

    def record_height(self, ball):
        if (self.closing or self.worker.done() or self.grip.busy or self.plane is None or self.job is not None
                or self.height_job is not None or self.heights is None):
            return
        self.recording = ball
        self.go.config(state="disabled")
        self.height_job = self.pool.submit(read_pose)
        self.height_state()

    def finish_height(self):
        ball = self.recording
        try:
            pose = self.height_job.result()
            previous = self.heights.get(ball)
            changed = any(reference(item) != reference(pose) for item in self.heights.values())
            if previous or changed:
                lines = []
                if changed:
                    lines.append("本次工具或用户坐标系与已有记录不同。")
                if previous:
                    lines.append(f"上次    {previous['z_mm']:.3f} mm    {reference(previous)}")
                lines.append(f"本次    {pose['z_mm']:.3f} mm    {reference(pose)}")
                lines.append(f"\n确认记录{BALLS[ball]}高度？原有记录会保留。")
                if not messagebox.askyesno("确认高度", "\n".join(lines), parent=self.root, default="no"):
                    return
            if self.closing or self.worker.done() or self.plane is None:
                return
            save_height(self.results, self.saved, ball, pose)
        except (OSError, ValueError) as exc:
            messagebox.showerror(f"未记录{BALLS[ball]}高度", str(exc), parent=self.root)
            return
        finally:
            self.height_job = None
            if not self.closing and not self.worker.done():
                self.go.config(state="normal")
                self.height_state()
        self.refresh_heights(f"{BALLS[ball]}高度已保存")

    def show_folder_link(self):
        if not self.files.winfo_manager():
            self.files.pack(anchor="w", side="bottom", padx=self.p(21), pady=self.p(18))

    def open_results(self):
        self.open_folder(self.saved or self.results)

    def open_folder(self, path):
        try:
            os.startfile(path)
        except OSError as exc:
            messagebox.showerror("无法打开目录", str(exc), parent=self.root)

    def motion(self, e):
        if self.plane is None or self.viewport is None:
            return
        x0, y0, w, h = self.viewport
        u = (e.x - x0 + 0.5) * SIZE[0] / w - 0.5
        v = (e.y - y0 + 0.5) * SIZE[1] / h - 0.5
        pos = self.plane.at(u, v)
        if pos is None:
            self.coords.config(text="移入画面查看", fg=DIM)
            return
        outside = not self.plane.inside(*pos)
        self.coords.config(text=f"X   {pos[0]:.1f} mm      Y   {pos[1]:.1f} mm" +
                           ("     外推" if outside else ""), fg="#985000" if outside else INK)

    def stream(self, model_path):
        # 单一取流线程只保留刚完成推理的帧，界面和标定不修改原图。
        net = Detector(model_path)
        cap = camera()
        try:
            start = monotonic()
            count = serial = 0
            rate = None
            while not self.stop.is_set():
                ok, frame = cap.read()
                if not ok or frame is None:
                    raise RuntimeError("相机没有返回画面，请检查连接并重新打开程序。")
                captured = monotonic()
                display = net.overlay(frame, net.predict(frame))
                count += 1
                serial += 1
                elapsed = monotonic() - start
                if elapsed >= 1:
                    rate = count / elapsed
                    start, count = monotonic(), 0
                self.packet = (serial, frame, display, rate, captured)
        finally:
            cap.release()

    def present(self, packet):
        self.frame_id, self.raw, bgr, rate, self.captured = packet
        if self.plane is not None and self.enabled.get():
            bgr = bgr.copy()
            draw_grid(bgr, self.plane)
        cw, ch = self.view.winfo_width(), self.view.winfo_height()
        factor = min(cw / SIZE[0], ch / SIZE[1])
        w, h = max(1, round(SIZE[0] * factor)), max(1, round(SIZE[1] * factor))
        x, y = (cw-w)//2, (ch-h)//2
        self.viewport = (x, y, w, h)
        shown = cv.resize(bgr, (w, h), interpolation=cv.INTER_LINEAR)
        self.photo = ImageTk.PhotoImage(Image.fromarray(cv.cvtColor(shown, cv.COLOR_BGR2RGB)))
        self.view.coords(self.item, x, y)
        self.view.itemconfigure(self.item, image=self.photo)
        self.view.itemconfigure(self.note, text="")
        suffix = f"     {rate:.1f} FPS" if rate else ""
        self.fps.config(text="FF-Camera     1280 × 720" + suffix)
        self.dot.config(fg=GREEN)
        if self.job is None and self.height_job is None and not self.grip.busy and self.go["state"] != "normal":
            self.go.config(state="normal")
            self.reuse.config(state="normal")

    def restore(self):
        if (self.raw is None or self.worker.done() or self.job is not None
                or self.height_job is not None or self.grip.busy):
            return
        try:
            current = max(boards(self.results), default=None)
            if current is None:
                raise BoardError("未找到棋盘格标定，请先完成一键标定。")
            plane = load_result(current)
        except Exception as exc:
            messagebox.showerror("无法使用上次标定", str(exc), parent=self.root)
            return
        self.plane, self.saved = plane, current
        self.activate("已载入")

    def start(self):
        if (self.raw is None or self.job is not None or self.worker.done()
                or self.closing or self.height_job is not None or self.grip.busy):
            return
        self.plane = None
        self.height_state()
        self.enabled.set(False)
        self.toggle.config(state="disabled")
        self.coords.config(text="标定后移动鼠标查看", fg=DIM)
        self.view.config(cursor="")
        for part in (self.count, self.rms, self.peak):
            part.config(text="—")
        if monotonic() - self.captured > 3:
            self.status.config(text="未标定", fg=RED)
            self.hint.config(text="相机画面已过期，请检查相机连接。", fg=RED)
            return
        self.go.config(state="disabled", text="正在标定…")
        self.reuse.config(state="disabled")
        self.status.config(text="计算中", fg=BLUE)
        self.hint.config(text="正在定位 54 个内角点…", fg=DIM)
        self.job = self.pool.submit(self.measure, self.raw)

    def measure(self, raw):
        plane = calibrate(raw)
        return plane, save_result(self.results, raw, plane)

    def finish(self):
        job, self.job = self.job, None
        self.go.config(text="一键标定", state="normal")
        try:
            self.plane, self.saved = job.result()
        except Exception as exc:
            self.status.config(text="标定失败", fg=RED)
            if self.saved is not None:
                self.reuse.config(state="normal")
                self.reuse.pack(after=self.go, fill="x", padx=self.p(24), ipady=self.p(4),
                                pady=(0, self.p(10)))
            if isinstance(exc, BoardError):
                self.hint.config(text=str(exc), fg=RED)
            else:
                self.hint.config(text="标定或保存失败，请查看错误信息。", fg=RED)
                messagebox.showerror("标定失败", str(exc), parent=self.root)
            return
        self.activate("已保存")

    def activate(self, state):
        self.reuse.pack_forget()
        # 棋盘拿走后仍使用这次标定。标记仅供核对，默认不遮挡台面。
        self.enabled.set(False)
        self.toggle.config(state="normal")
        self.status.config(text=state, fg=GREEN)
        self.count.config(text="54 / 54")
        self.rms.config(text=f"{self.plane.rms:.3f} mm")
        self.peak.config(text=f"{self.plane.peak:.3f} mm")
        stamp = self.saved.name
        self.hint.config(text=f"{stamp[4:6]} 月 {stamp[6:8]} 日  {stamp[9:11]}:{stamp[11:13]}:{stamp[13:15]}\n"
                         "可移走棋盘格，原点保持不变。\n相机或台面移动后请重新标定。", fg=DIM)
        self.view.config(cursor="crosshair")
        self.coords.config(text="移动鼠标查看", fg=DIM)
        self.show_folder_link()
        self.refresh_heights()

    def tick(self):
        if self.closing:
            return
        if self.grip.busy:
            if self.worker.done() or (self.raw is not None and monotonic() - self.captured > 3):
                self.grip.cancel()
            self.grip.poll()
        if self.job is not None and self.job.done():
            self.finish()
        if self.worker.done():
            self.go.config(state="disabled")
            self.reuse.config(state="disabled")
            self.dot.config(fg=RED)
            self.fps.config(text="识别已停止")
            self.view.itemconfigure(self.item, image="")
            self.view.itemconfigure(self.note, text=str(self.worker.exception()), fill="#ffdbd5")
            self.raw = self.plane = None
            self.height_job = None
            self.height_state()
            self.coords.config(text="无实时画面")
            self.toggle.config(state="disabled")
            self.grip.check.config(state="disabled")
            if self.job is None and not self.grip.busy:
                return
        else:
            if self.height_job is not None and self.height_job.done():
                self.finish_height()
            packet = self.packet
            if packet is not None and packet[0] != self.frame_id:
                self.present(packet)
        self.tick_id = self.root.after(15, self.tick)

    def close(self):
        self.closing = True
        self.grip.cancel()
        self.root.after_cancel(self.tick_id)
        self.stop.set()
        self.root.withdraw()
        if self.grip.busy:
            self.grip.process.join(timeout=3)
            self.grip.reader.close()
        self.pool.shutdown(wait=True)
        self.root.destroy()


if __name__ == "__main__":
    ctypes.windll.user32.SetProcessDPIAware()
    cv.setNumThreads(4)
    window = tk.Tk()
    App(window, (HERE if FROZEN else HOME / "识别模型") / "balls.onnx", HOME / "标定结果")
    window.mainloop()
