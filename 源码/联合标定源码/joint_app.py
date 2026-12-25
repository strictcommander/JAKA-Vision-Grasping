"""桌面与 JAKA 的平面坐标联合标定。启动不连接设备，只有手动读数和单张拍摄。"""
from concurrent.futures import ThreadPoolExecutor
import ctypes
import os
from pathlib import Path
import sys
import tkinter as tk
from tkinter import messagebox

import cv2 as cv
import numpy as np
from PIL import Image, ImageTk

HERE = Path(__file__).resolve().parent
FROZEN = getattr(sys, "frozen", False)
HOME = Path(sys.executable).parent if FROZEN else HERE.parent.parent
SHARED = HOME / "源码" / "台面标定源码"
if not FROZEN:
    sys.path.insert(0, str(SHARED))

from acquire import capture_table, read_still_pose
from geometry import ERROR_MM, Z_SPAN_MM, ErrorLimitExceeded
from plane import SIZE
from registration import NAMES, Session

BG, WHITE, INK, DIM = "#f1f4f9", "#ffffff", "#14243e", "#50627c"
RULE, BLUE, TINT, GREEN, RED = "#dce4ee", "#2456e7", "#eaf0ff", "#00795e", "#b43127"


class App:
    def __init__(self, root, directory):
        self.root, self.directory = root, directory
        self.pool = ThreadPoolExecutor(max_workers=1)
        self.work = self.session = self.photo = self.viewport = None
        self.focus = None
        sw, sh = root.winfo_screenwidth(), root.winfo_screenheight()
        self.scale = min(ctypes.windll.user32.GetDpiForSystem() / 96, sw / 1140, sh / 810)
        p = self.p
        w, h = min(p(1390), round(sw * .95)), min(p(853), round(sh * .89))
        root.title("桌面机械臂联合标定 · 三指中心")
        root.geometry(f"{w}x{h}+{(sw-w)//2}+{max(0, (sh-h)//2-p(24))}")
        root.minsize(p(1060), p(694))
        root.configure(bg=BG)
        root.iconbitmap(default=str((HERE if FROZEN else SHARED) / "app.ico"))
        root.protocol("WM_DELETE_WINDOW", self.close)
        self.layout()
        self.reload()

    def p(self, x):
        return round(x * self.scale)

    def font(self, size, strong=False):
        return ("Microsoft YaHei UI", -self.p(size), "bold" if strong else "normal")

    def text(self, parent, title, size=14, color=INK, strong=False, **extra):
        return tk.Label(parent, text=title, font=self.font(size, strong), anchor="w",
                        justify="left", bg=parent["bg"], fg=color, bd=0, padx=0, pady=0, **extra)

    def button(self, parent, title, function, primary=False):
        return tk.Button(parent, text=title, command=function, font=self.font(14, True),
                         relief="flat", bd=0, padx=self.p(13), pady=self.p(8), takefocus=False,
                         bg=BLUE if primary else TINT, fg=WHITE if primary else BLUE,
                         activebackground="#d8e4ff", activeforeground=BLUE, disabledforeground="#8190a7",
                         cursor="hand2")

    def layout(self):
        p = self.p
        bar = tk.Frame(self.root, bg=WHITE)
        bar.pack(fill="x")
        logo = tk.Canvas(bar, width=p(35), height=p(35), bg=WHITE, highlightthickness=0)
        logo.pack(side="left", padx=(p(24), p(10)), pady=p(16))
        for x in range(3):
            for y in range(3):
                logo.create_rectangle(p(x*12), p(y*12), p(x*12+10), p(y*12+10),
                                      width=0, fill=GREEN if x == y == 1 else BLUE if (x+y)%2 == 0 else "#c6d8fb")
        self.text(bar, "桌面机械臂联合标定", 22, INK, True).pack(side="left")
        self.text(bar, "只读位置 · 不控制运动", 14, GREEN, True).pack(side="left", padx=p(20))
        self.open_btn = self.button(bar, "打开记录 ↗", self.open_folder)
        self.new_btn = self.button(bar, "重新对点", self.new)
        self.reload_btn = self.button(bar, "重新读取", self.reload)
        for i, btn in enumerate((self.open_btn, self.new_btn, self.reload_btn)):
            btn.pack(side="right", padx=(0, p(24 if not i else 9)))

        self.build_workspace(self.root)

    def build_workspace(self, parent):
        """独立标定窗口和一体版共用同一个五点记录与验证界面。"""
        p = self.p
        base = tk.Frame(parent, bg=BG)
        base.pack(fill="both", expand=True, padx=p(18), pady=p(17))
        foot = tk.Frame(base, bg=WHITE)
        foot.pack(side="bottom", fill="x", pady=(p(14), 0))
        self.solve_btn = self.button(foot, "计算并保存", self.calculate, True)
        self.solve_btn.configure(padx=p(24), pady=p(13), font=self.font(16, True))
        self.solve_btn.pack(side="right", padx=p(18), pady=p(14))
        self.hint = self.text(foot, "", 15, INK, True, wraplength=p(825))
        self.hint.pack(fill="x", expand=True, padx=p(18), pady=(p(11), p(4)))
        self.detail = self.text(foot, "", 13, DIM)
        self.detail.pack(fill="x", padx=p(18), pady=(0, p(11)))

        left = tk.Frame(base, bg=WHITE, width=p(390))
        left.pack(side="left", fill="y", padx=(0, p(14)))
        left.pack_propagate(False)
        col = tk.Frame(left, bg=WHITE)
        col.pack(fill="both", expand=True, padx=p(19), pady=p(17))
        line = tk.Frame(col, bg=WHITE)
        line.pack(fill="x")
        self.text(line, "三指中心对点", 19, INK, True).pack(side="left")
        self.progress = self.text(line, "", 15, BLUE, True)
        self.progress.pack(side="right")
        self.text(col, "三指围成的中心对准标记，停稳后记录。\n手腕可转动，保持手指开合和中心高度一致。",
                  14, DIM).pack(fill="x", pady=p(10))
        header = tk.Frame(col, bg=WHITE)
        header.pack(fill="x", pady=(p(6), p(4)))
        self.text(header, "点位", 13, DIM).pack(side="left")
        self.text(header, "工具点原始 X / Y  ·  mm", 13, DIM).pack(side="right")
        self.rows = []
        for i, title in enumerate(NAMES):
            tk.Frame(col, bg=RULE, height=1).pack(fill="x")
            row = tk.Frame(col, bg=WHITE)
            row.pack(fill="x", expand=True)
            btn = self.button(row, f"{i+1}   记录{title}", lambda k=i: self.start(k))
            btn.pack(side="left", pady=p(4))
            btn.bind("<Enter>", lambda e, k=i: self.highlight(k))
            btn.bind("<Leave>", lambda e: self.highlight(None))
            value = self.text(row, "未记录", 14, DIM)
            value.pack(side="right")
            self.rows.append((btn, value))
        tk.Frame(col, bg=RULE, height=1).pack(fill="x")
        self.meta = self.text(col, "", 13, DIM)
        self.meta.pack(fill="x", pady=(p(12), p(6)))
        self.text(col, f"三指中心高度差 ≤ {Z_SPAN_MM:g} mm    允许不同朝向", 13, DIM).pack(fill="x")

        right = tk.Frame(base, bg=WHITE)
        right.pack(fill="both", expand=True)
        top = tk.Frame(right, bg=WHITE)
        top.pack(fill="x", padx=p(17), pady=(p(14), p(8)))
        self.title = self.text(top, "九宫格点位", 19, INK, True)
        self.title.pack(side="left")
        self.shot = self.button(top, "拍摄九宫格", self.capture, True)
        self.shot.pack(side="right")
        self.undo = self.button(top, "撤回选点", self.undo_mark)
        self.undo.pack(side="right", padx=p(8))
        self.guide = self.text(right, "", 14, DIM)
        self.guide.pack(fill="x", padx=p(17), pady=(0, p(12)))
        self.xy = self.text(right, "", 14, INK, True)
        self.xy.pack(side="bottom", fill="x", padx=p(17), pady=p(13))
        self.canvas = tk.Canvas(right, highlightthickness=0, bg="#f4f7fc")
        self.canvas.pack(fill="both", expand=True, padx=p(17))
        self.canvas.bind("<Configure>", lambda e: self.draw())
        self.canvas.bind("<Button-1>", self.mark)
        self.canvas.bind("<Motion>", self.move)
        self.canvas.bind("<Leave>", lambda e: self.clear_cursor())

    def notice(self, msg, color=INK):
        self.hint.config(text=msg, fg=color)

    def reload(self):
        if self.work:
            return
        self.session = None
        try:
            self.session = Session(self.directory)
            self.refresh()
        except Exception as exc:
            self.session = None
            self.refresh()
            self.notice(f"读取失败，{exc}", RED)

    def refresh(self):
        s = self.session
        idle = self.work is None
        edit = bool(s and not s.result and idle)
        def enable(btn, ok):
            btn.config(state="normal" if ok else "disabled")
        enable(self.reload_btn, idle)
        enable(self.new_btn, idle and s and s.folder)
        enable(self.open_btn, idle and self.directory.is_dir())
        enable(self.undo, edit and s.pixels)
        enable(self.solve_btn, edit and s.ready)
        self.solve_btn.config(bg=BLUE if edit and s.ready else TINT)
        enable(self.shot, edit)
        self.shot.config(text="重拍九宫格" if s and s.photo else "拍摄九宫格", bg=BLUE if edit else TINT)
        poses = s.poses if s else [None]*5
        count = sum(bool(p) for p in poses)
        self.progress.config(text=f"{count} / 5")
        for i, (btn, val) in enumerate(self.rows):
            pose = poses[i]
            enable(btn, edit)
            btn.config(text=f"{i+1}   {'重录' if pose and edit else '记录'}{NAMES[i]}",
                       fg=GREEN if pose else BLUE, bg="#e6f6f0" if pose else TINT)
            text = "%.2f  /  %.2f" % tuple(pose["actual_position"][:2]) if pose else "未记录"
            val.config(text=text, fg=GREEN if pose else DIM)
        first = next((p for p in poses if p), None)
        ref = (first["current_tool_id"], first["current_user_id"]) if first else (s.required if s else None)
        ref_text = "工具 %d    用户坐标系 %d" % ref if ref else "首次记录时读取工具和用户坐标系"
        if first:
            ref_text += f"    Z {first['z_mm']:.2f} mm"
        self.meta.config(text=ref_text)
        n = len(s.pixels) if s else 0
        has = bool(s and s.photo)
        self.title.config(text=f"九宫格原图    {n} / 4" if has else "九宫格示意图")
        self.guide.config(text=("拍摄前请移开遮挡物，关闭占用相机的“台面标定”。" if not has else
                                f"请点 {n+2} 号点 · {NAMES[n+1]}内交点。顺序为左上、右上、左下、右下。" if n < 4 else
                                "四个内交点已标记。中心由两条对角线的交点确定。"))
        self.canvas.config(cursor="crosshair" if has else "")
        self.detail.config(text=(f"台面标定  {s.source.name}     ·     右下点单独验证     ·     误差限 {ERROR_MM:g} mm"
                                 if s else "只读取既有台面标定文件，原始记录保持不变。"))
        self.clear_cursor()
        self.draw()
        if s and s.result:
            r = s.result
            name = "三指中心" if r.get("model") == "three_finger_center" else "旧版联合标定"
            confirmed = r.get("error_confirmed")
            state = "超限已确认" if confirmed else f"{name}已保存"
            self.notice(f"{state}    最大拟合偏差 {r['max_mm']:.3f} mm    右下验证 {r['check_mm']:.3f} mm"
                        f"    姿态差 {r['orientation_span_deg']:.1f}°", "#9b5000" if confirmed else GREEN)
            self.detail.config(text=f"坐标按中心点的手腕朝向给出    ·    拟合均方根 {r['rms_mm']:.2f} mm"
                                    f"    ·    高度差 {r['z_span_mm']:.2f} mm")
        elif edit:
            if s.ready:
                self.notice("五点已齐。点击“计算并保存”校正手腕姿态并检查三指中心误差。", BLUE)
            elif not count:
                self.notice("可先记录中心位置，之后移开机械臂拍摄九宫格。")
            elif not has:
                self.notice("机械臂记录已保存。请保持相机和九宫格固定，露出四个内交点再拍摄。")
            elif n < 4:
                self.notice("照片已固定。按提示点击四个内交点，画面只用于选点。")
            else:
                self.notice("请用同样的手指开合对准各点。每次记录后自动保存草稿。")

    def draw(self):
        c, s = self.canvas, self.session
        c.delete("all")
        self.viewport = None
        w, h = c.winfo_width(), c.winfo_height()
        if w < 10 or h < 10:
            return
        if s is None or s.frame is None:
            side = min(w*.72, h*.82)
            x, y, delta = (w-side)/2, (h-side)/2, side/3
            for k in range(4):
                line = "#8298ba" if k in (1, 2) else "#b1c1d9"
                c.create_line(x+k*delta, y, x+k*delta, y+side, fill=line, width=2)
                c.create_line(x, y+k*delta, x+side, y+k*delta, fill=line, width=2)
            coords = [(x+u*delta, y+v*delta) for u, v in ((1.5,1.5),(1,1),(2,1),(1,2),(2,2))]
            self.photo = None
        else:
            ratio = min(w / SIZE[0], h / SIZE[1])
            tw, th = round(SIZE[0]*ratio), round(SIZE[1]*ratio)
            ox, oy = (w-tw)//2, (h-th)//2
            self.viewport = ox, oy, tw, th
            self.photo = ImageTk.PhotoImage(Image.fromarray(cv.cvtColor(s.frame, cv.COLOR_BGR2RGB)).resize(
                (tw, th), Image.Resampling.LANCZOS))
            c.create_image(ox, oy, anchor="nw", image=self.photo)
            coords = [None] + [(ox+(u+.5)*tw/SIZE[0]-.5, oy+(v+.5)*th/SIZE[1]-.5) for u, v in s.pixels]
            if len(coords) == 5:
                a, b, d = np.linalg.solve(s.plane.h, [x/1000 for x in s.table()[0]]+[1.0])
                coords[0] = (ox+(a/d+.5)*tw/SIZE[0]-.5, oy+(b/d+.5)*th/SIZE[1]-.5)
        if len(coords) == 5:
            for i, j in ((1,4), (2,3)):
                c.create_line(*coords[i], *coords[j], dash=(5,4), fill=BLUE, width=2)
        self.coords = coords
        self.pins()

    def highlight(self, index):
        self.focus = index
        self.pins()

    def pins(self):
        c, s, p = self.canvas, self.session, self.p
        c.delete("pins")
        for i, pt in enumerate(getattr(self, "coords", [])):
            if pt is None:
                continue
            x, y = pt
            ink = GREEN if s and s.poses[i] else BLUE
            r = p(4)
            c.create_oval(x-r,y-r,x+r,y+r,fill=ink,outline=WHITE,width=2,tags="pins")
            if i == self.focus:
                r = p(13)
                c.create_oval(x-r,y-r,x+r,y+r,outline=ink,width=3,tags="pins")
            sx, sy = ((0,1),(-1,-1),(1,-1),(-1,1),(1,1))[i]
            cx, cy = x+sx*p(32), y+sy*p(22)
            c.create_rectangle(cx-p(30), cy-p(12), cx+p(30), cy+p(12), fill=ink, width=0, tags="pins")
            c.create_text(cx, cy, text=f"{i+1} {NAMES[i]}", fill=WHITE, font=self.font(13,True), tags="pins")

    def pixel(self, e):
        if self.viewport:
            ox, oy, tw, th = self.viewport
            if ox <= e.x < ox+tw and oy <= e.y < oy+th:
                return [min(n-1, max(0, (t-o+.5)*n/d-.5)) for t,o,n,d in
                        ((e.x,ox,SIZE[0],tw),(e.y,oy,SIZE[1],th))]

    def clear_cursor(self):
        self.canvas.delete("zoom")
        s = self.session
        if s and len(s.pixels) == 4:
            x, y = s.table()[0]
            title = f"中心    X {x:.2f}    Y {y:.2f} mm    ·    移动鼠标查看坐标"
        else:
            title = "1 为正中间格子的中心，2 至 5 为四条内线的交点。"
        self.xy.config(text=title)

    def move(self, e):
        pix = self.pixel(e)
        if pix is None:
            self.clear_cursor()
            return
        s, c = self.session, self.canvas
        xy, arm = s.project(*pix)
        if xy is None:
            return
        text = "桌面    %.2f / %.2f mm" % tuple(xy)
        if arm is not None:
            text += "     →     机械臂（中心点朝向）    %.2f / %.2f mm" % tuple(arm)
        if not s.plane.inside(*xy):
            text += "    ·    棋盘范围外"
        self.xy.config(text=text)
        c.delete("zoom")
        if len(s.pixels) < 4:
            # 放大未标记的原图供目视对准，点击位置始终按原始像素计算。
            r = self.p(63)
            x = e.x+r+22 if e.x+2*r+29 < c.winfo_width() else e.x-r-22
            y = max(r+3, min(e.y, c.winfo_height()-r-3))
            patch = cv.getRectSubPix(s.frame, (35,35), tuple(pix))
            self.zoom = ImageTk.PhotoImage(Image.fromarray(cv.cvtColor(patch, cv.COLOR_BGR2RGB)).resize(
                (r*2+1,r*2+1), Image.Resampling.NEAREST))
            c.create_image(x,y,image=self.zoom,tags="zoom")
            c.create_rectangle(x-r,y-r,x+r,y+r,outline=INK,width=2,tags="zoom")
            for sign in (-1,1):
                c.create_line(x+sign*4,y,x+sign*r,y,fill=RED,tags="zoom")
                c.create_line(x,y+sign*4,x,y+sign*r,fill=RED,tags="zoom")

    def change(self, **kwargs):
        try:
            self.session.commit(**kwargs)
            self.refresh()
        except Exception as exc:
            self.notice(str(exc), RED)

    def mark(self, e):
        pix, s = self.pixel(e), self.session
        if self.work or pix is None or s.result or len(s.pixels) == 4:
            return
        self.change(pixels=[*s.pixels, pix])

    def undo_mark(self):
        if not self.work and self.session.pixels:
            self.change(pixels=self.session.pixels[:-1])

    def new(self):
        if messagebox.askyesno("重新对点", "重新对点将替换当前草稿，通过验证后覆盖原联合标定。继续吗？", parent=self.root):
            self.change(new=True)

    def calculate(self):
        # 弹窗期间不持有文件锁，确认后由同一会话复查记录和偏差再保存。
        try:
            self.session.commit(final=True)
        except ErrorLimitExceeded as exc:
            if not messagebox.askyesno(
                    "联合标定误差超限",
                    f"{exc}\n\n继续后，抓球程序将使用这组坐标，抓取位置可能偏移。"
                    "\n是否继续保存？选“否”保留五个点，返回修改。",
                    icon="warning", default="no", parent=self.root):
                self.notice(f"{exc} 已保留草稿。", RED)
                return
            self.change(final=True, confirmed_errors=exc.errors)
        except Exception as exc:
            self.notice(str(exc), RED)
        else:
            self.refresh()

    def open_folder(self):
        s = self.session
        os.startfile(str(s.folder if s and s.folder else self.directory))

    def capture(self):
        if self.session.photo and not messagebox.askyesno(
                "重拍九宫格", "新照片将覆盖当前草稿照片，需要重新标记四个交点。确认相机和纸张没有移动？",
                parent=self.root):
            return
        self.start(None)

    def start(self, index):
        s = self.session
        if self.work or not s or s.result:
            return
        if index is not None and s.poses[index] and not messagebox.askyesno(
                "重新记录", f"将重新读取并覆盖{NAMES[index]}的位置。继续吗？", parent=self.root):
            return
        try:
            s.check()
        except Exception as exc:
            self.notice(str(exc), RED)
            return
        self.work = self.pool.submit(capture_table if index is None else read_still_pose)
        self.refresh()
        self.notice("正在拍摄九宫格…" if index is None else f"正在读取{NAMES[index]}位置，请保持停稳…", BLUE)
        self.root.after(40, self.finish, index)

    def finish(self, index):
        if not self.work.done():
            self.root.after(40, self.finish, index)
            return
        job, self.work = self.work, None
        try:
            value = job.result()
            if index is None:
                self.session.commit(frame=value)
            else:
                self.session.record(index, value)
            self.refresh()
            if index is not None and not self.session.ready:
                self.notice(f"{NAMES[index]}已记录。手腕朝向可以变化，保持三指开合和中心高度一致。", GREEN)
        except Exception as exc:
            self.refresh()
            self.notice(f"未记录，{exc}", RED)

    def close(self):
        self.pool.shutdown(wait=False, cancel_futures=True)
        self.root.destroy()


if __name__ == "__main__":
    ctypes.windll.user32.SetProcessDPIAware()
    cv.setNumThreads(2)
    main = tk.Tk()
    App(main, HOME / "标定结果")
    main.mainloop()
