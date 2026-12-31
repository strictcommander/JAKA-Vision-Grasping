"""三球抓取控制台。待机可只读预检路线，只有点击任务按钮后才允许动作。"""
if __name__ == "__main__":
    import multiprocessing
    multiprocessing.freeze_support()

from concurrent.futures import ThreadPoolExecutor
from contextlib import closing
import ctypes
import os
from pathlib import Path
from queue import SimpleQueue
import subprocess
import sys
from threading import Event, Lock, Thread
from time import monotonic, perf_counter
from types import MappingProxyType
import tkinter as tk
from tkinter import messagebox

FROZEN = getattr(sys, "frozen", False)
HERE = Path(__file__).resolve().parent
HOME = Path(sys.executable).parent if FROZEN else HERE.parents[1]
if not FROZEN:
    sys.path[:0] = [str(HERE.parent / name) for name in ("台面标定源码", "联合标定源码")]

import cv2 as cv
import numpy as np
from PIL import Image, ImageTk
from arm_motion import ArmConnection, MotionSpeed
from pick_ready import Preparation
from pick_settings import build_settings, read_speeds, settings_ready, settings_valid
from ball_vision import BallVision
from grip_motion import CLOSING_DRIVE
from pick_score import ROUND_SECONDS
from pick_auto import Automatic, Forecast, ORDER, available, same_positions, scene_positions
from pick_log import RunLog
from pick_offsets import Corrections, DEFAULTS, MAX_DOWN, MAX_RIGHT, Offset, load_offsets, save_offsets
from pick_task import (BALLS, DIAMETER, FRESH, UnconfirmedReturn, Task, confirmed_over_limit, frame,
                       load_home, load_profiles, measure_home, pick_z, save_home, single_target)

from pick_glass import (BG, PANEL, WHITE, INK, MUTED, BLUE, GREEN, RED, GOLD, TINT, LINE,
                        GlassDesk, GlassButton, check, emblem, rounded_frame)
MODEL = (HERE if FROZEN else HOME / "识别模型") / "balls.onnx"
ICON = (HERE if FROZEN else HERE.parent / "台面标定源码") / "app.ico"
LOG_DIR = HOME / "运行日志"


def horizontal(mm):
    return f"{'右移' if mm > 0 else '左移'} {abs(mm):g} mm" if mm else "水平不偏移"


def offset_note(offsets, balls=None):
    parts = []
    for name, label in BALLS.items():
        item = offsets[name]
        ball = balls.get(name) if balls else None
        if ball and ball.inside and ball.cell is not None:
            parts.append(f"{label}第 {ball.cell} 格{horizontal(item.right(ball.cell))}")
        elif len(set(item.right_mm)) == 1:
            parts.append(label + horizontal(item.right(1)))
        else:
            parts.append(label + "按格偏移")
    return "  ·  ".join(parts)


def open_data(root, model):
    home = load_home(root)
    vision = BallVision(root, model)
    session = vision.session
    profiles = load_profiles(root)
    if frame(home) != frame(session.result) or any(
            (p.current_tool_id, p.current_user_id) != frame(home) for p in profiles.values()):
        raise ValueError("标定数据与初始位置的工具或用户坐标系不一致。")
    if session.result["offset_rank"] != 3:
        raise ValueError("新一组未确定三指中心偏移，请重新对点。")
    confirmed_over_limit(session.result)
    session.check()
    return home, vision, profiles


class Console:
    standby = cleaning = None
    checking = False
    check_progress = (0,0,"")
    checked_speeds = None
    pending_height = None
    device_issue = release_error = ""

    def __init__(self, root, directory=HOME/"标定结果", model=MODEL):
        self.root, self.directory, self.model = root, directory, model
        # 预检、回位、抓取串行访问同一机械臂。相机和灵巧手各用独立工作线程。
        self.pool = ThreadPoolExecutor(max_workers=1, thread_name_prefix="机械臂")
        self.io_pool = ThreadPoolExecutor(max_workers=2, thread_name_prefix="待机")
        self.connection = ArmConnection()
        self.events = SimpleQueue()
        self.scene_lock = Lock()
        self.data = self.scene = self.shown = self.job = self.stream = None
        self.stopping = self.closing = self.open_cal = False
        self.recording = False
        self.cancel, self.halt = Event(), Event()
        self.fixed_positions = None
        self.offsets = DEFAULTS
        self.failed = False
        self.link_note = self.route_note = ""
        self.log_issue = ""
        self.active_log = None
        self.preparing = None
        self.prep_cancel = Event()
        self.routes = {}
        self.attempted = None
        self.last_ui = monotonic()
        self.warning = ""
        self.ready = tk.BooleanVar(value=False)
        sw,sh = root.winfo_screenwidth(),root.winfo_screenheight()
        self.scale = min(ctypes.windll.user32.GetDpiForSystem()/96, sw/1210, sh/865)
        w,h = min(round(sw*.96),self.p(1430)),min(round(sh*.91),self.p(856))
        root.title("智能抓球")
        root.geometry(f"{w}x{h}+{(sw-w)//2}+{max(0,(sh-h)//2-self.p(20))}")
        root.minsize(self.p(1130),self.p(740))
        root.configure(bg=BG)
        root.iconbitmap(default=str(ICON))
        self.layout()
        root.protocol("WM_DELETE_WINDOW",self.close)
        root.bind("<Escape>",lambda _:self.stop())
        self.restart()
        self.tick()

    def p(self,n):
        return round(n*self.scale)

    def label(self,parent,text="",size=14,color=INK,bold=False,**kwargs):
        return tk.Label(parent,text=text,font=("Microsoft YaHei UI",-self.p(size),"bold" if bold else "normal"),
                        fg=color,bg=parent["bg"],anchor="w",justify="left",bd=0,**kwargs)

    def button(self,parent,title,command,primary=False,**style):
        return GlassButton(parent,title,command,self.p,primary,**style)

    def layout(self):
        p = self.p
        self.desk = GlassDesk(self.root,p)
        for i in range(3):
            self.root.columnconfigure(i,weight=1,uniform="ball")
        self.root.rowconfigure(1,weight=1)
        margin,gap = p(15),p(10)
        bar = self.desk.panel(27)
        bar.grid(row=0,column=0,columnspan=4,sticky="ew",padx=margin,pady=(p(12),gap))
        emblem(bar,"logo",p(34)).pack(side="left",padx=(p(20),p(10)),pady=(p(13),p(17)))
        self.label(bar,"智能抓球",23,INK,True).pack(side="left")
        self.meta = self.label(bar,"正在读取最新标定…",14,MUTED)
        self.reload = self.button(bar,"重新读取",self.restart,size=14)
        self.reload.pack(side="right",padx=(p(7),p(16)))
        self.calibrate = self.button(bar,"联合标定  ↗",self.calibration,size=14)
        self.calibrate.pack(side="right")
        self.edit_offsets = self.button(bar,"抓取偏移",self.offset_editor,size=14)
        self.edit_offsets.pack(side="right",padx=p(7))
        self.logs_btn = self.button(bar,"运行日志  ↗",self.open_logs,size=14)
        self.logs_btn.pack(side="right")
        self.meta.pack(side="left",padx=p(18),fill="x",expand=True)
        self.meta.bind("<Configure>",lambda e:self.meta.config(wraplength=max(p(180),e.width-p(4))))
        footer = self.desk.panel(26)
        footer.grid(row=3,column=0,columnspan=4,sticky="ew",padx=margin,pady=(gap,p(10)))
        self.cancel_btn = self.button(footer,"停止动作    Esc",self.stop,padx=24,pady=13)
        self.cancel_btn.pack(side="right",padx=p(16),pady=(p(10),p(14)))
        self.messages = tk.Frame(footer,bg=PANEL)
        self.messages.pack(fill="both",expand=True,padx=p(21),pady=(p(11),p(15)))
        self.state = self.label(self.messages,"等待相机",16,INK,True,wraplength=p(740))
        self.state.pack(fill="x",pady=(0,p(4)))
        self.messages.bind("<Configure>",lambda e:self.state.config(wraplength=max(p(220),e.width-p(6))))
        self.label(self.messages,"手动停止后不会自动松手或回位。遇险请按现场急停。",13,MUTED).pack(fill="x")
        right = self.desk.panel(25)
        right.configure(width=p(401))
        right.grid(row=1,column=3,rowspan=2,sticky="nsew",padx=(gap,margin))
        right.pack_propagate(False)
        card = tk.Frame(right,bg=PANEL)
        card.pack(fill="both",expand=True,padx=p(19),pady=(p(13),p(17)))
        top=tk.Frame(card,bg=PANEL)
        top.pack(fill="x")
        self.record=self.button(top,"记录当前初始位",self.record_home,size=13,padx=12,pady=6)
        self.record.pack(side="right")
        self.label(top,"初始位置  /  放球点",17,INK,True).pack(side="left")
        self.xyz = self.label(card,"—",15,BLUE,True)
        self.xyz.pack(fill="x",pady=(p(6),p(2)))
        self.rpy = self.label(card,"—",13,MUTED)
        self.rpy.pack(fill="x")
        self.go_home = self.button(card,"回到初始位置",lambda:self.begin(None),pady=7)
        self.go_home.pack(fill="x",pady=(p(7),p(7)))
        tk.Frame(card,bg=LINE,height=max(1,p(1))).pack(fill="x")
        self.settings = build_settings(self, card)
        tk.Frame(card,bg=LINE,height=max(1,p(1))).pack(fill="x")
        actions = tk.Frame(card,bg=WHITE)
        actions.pack(fill="x",pady=(p(7),p(4)))
        self.precheck_btn = self.button(actions,"运动前检查（张手）",self.check_before_motion,size=13,pady=9)
        self.precheck_btn.pack(side="left",expand=True,fill="x",padx=(0,p(5)))
        self.auto_btn = self.button(actions,"自动抓取",lambda:self.begin("auto"),True,size=16,pady=9)
        self.auto_btn.pack(side="left",expand=True,fill="x")
        self.prep_note = self.label(card,"正在读取标定和参数",13,MUTED,True,wraplength=p(342))
        self.prep_note.pack(fill="x")
        safety = rounded_frame(card,"#fff1d9",p(13))
        safety.pack(side="bottom",fill="x",pady=(p(5),0))
        self.arm_check = check(safety,p,"已确认空手、现场无人靠近\n已清空路径、下降区和放球点",
                               self.ready,self.controls,safety=True)
        self.arm_check.pack(fill="x",padx=p(12),pady=p(5))

        def fit_detail(event):
            size = 12 if event.width < p(220) else 13
            event.widget.configure(font=("Microsoft YaHei UI",-p(size)),
                                   wraplength=max(p(100),event.width-p(3)))

        self.rows, self.locations = {}, {}
        for i,(key,name) in enumerate(BALLS.items()):
            cell=self.desk.panel(22)
            cell.grid(row=2,column=i,sticky="nsew",padx=(margin if not i else gap,0),pady=(gap,0))
            head=tk.Frame(cell,bg=PANEL)
            head.pack(fill="x",padx=p(14),pady=(p(11),p(4)))
            emblem(head,key,p(22)).pack(side="left",padx=(0,p(7)))
            self.label(head,name,17,INK,True).pack(side="left")
            self.label(head,f"约 {DIAMETER[key]} mm",12,MUTED).pack(side="left",padx=p(8))
            place=self.label(head,"—",13,MUTED,True)
            place.pack(side="right")
            self.locations[key]=place
            detail=self.label(cell,"—",13,MUTED)
            detail.pack(fill="x",padx=p(12))
            detail.bind("<Configure>",fit_detail)
            val=self.label(cell,"等待识别",13,MUTED,True)
            val.pack(fill="x",padx=p(14),pady=(p(5),p(7)))
            btn=self.button(cell,"单抓"+name+"（不避让其他球）",lambda k=key:self.begin(k),True)
            btn.pack(fill="x",padx=p(12),pady=(0,p(13)))
            self.rows[key]=(detail,val,btn)
        picture = self.desk.panel(25)
        picture.grid(row=1,column=0,columnspan=3,sticky="nsew",padx=(margin,0))
        hdr = tk.Frame(picture,bg=PANEL)
        hdr.pack(fill="x",padx=p(18),pady=(p(12),p(9)))
        self.label(hdr,"实时识别",17,INK,True).pack(side="left")
        self.label(hdr,"九宫格 1–9   ·   十字为框心，球心坐标已修正视差",13,MUTED).pack(side="left",padx=p(15))
        self.cam = self.label(hdr,"FF-Camera",13,MUTED)
        self.cam.pack(side="right")
        self.tip = self.label(picture,"",13,MUTED,wraplength=p(670))
        self.tip.pack(side="bottom",fill="x",padx=p(17),pady=(0,p(14)))
        self.route = self.label(picture,"",14,INK,True,wraplength=p(670))
        self.route.pack(side="bottom",fill="x",padx=p(17),pady=(p(7),p(2)))
        def fit_text(event):
            for label in (self.tip,self.route):
                label.config(wraplength=max(p(200),event.width-p(34)))
        picture.bind("<Configure>",fit_text)
        bezel = rounded_frame(picture,"#152236",p(14))
        bezel.pack(fill="both",expand=True,padx=p(12))
        self.screen = tk.Canvas(bezel,bg=bezel["bg"],highlightthickness=0)
        self.screen.pack(fill="both",expand=True,padx=p(5),pady=p(5))
        self.screen.bind("<Configure>",lambda e:self.draw())

    def draw(self):
        c = self.screen
        w,h = c.winfo_width(),c.winfo_height()
        if min(w,h)<10:
            return
        c.delete("all")
        if self.shown is None:
            c.create_text(w/2,h/2,text=self.cam["text"],fill=WHITE,font=("Microsoft YaHei UI",-self.p(18)))
            return
        vision = self.data[1]
        factor=min(w/1280,h/720)
        tw,th=round(1280*factor),round(720*factor)
        frame=cv.resize(self.shown.frame,(tw,th),interpolation=cv.INTER_AREA)
        # 先将标定的格线换算到预览尺寸，保持缩放后的线宽和编号清晰。
        scale=np.array([tw/1280,th/720])
        outer=np.rint((vision.outer_px+.5)*scale-.5).astype(np.int32)
        inner=np.rint((vision.inner_px+.5)*scale-.5).astype(np.int32)
        cv.polylines(frame,list(inner),False,(72,120,92),max(1,self.p(2)),cv.LINE_AA)
        cv.polylines(frame,list(inner),False,(165,234,192),1,cv.LINE_AA)
        cv.polylines(frame,[outer],True,(0,54,28),max(2,self.p(4)),cv.LINE_AA)
        cv.polylines(frame,[outer],True,(103,255,165),max(1,self.p(2)),cv.LINE_AA)
        self.photo=ImageTk.PhotoImage(Image.fromarray(cv.cvtColor(frame,cv.COLOR_BGR2RGB)))
        ox,oy=(w-tw)//2,(h-th)//2
        c.create_image(ox,oy,image=self.photo,anchor="nw")
        for i in range(9):
            row,col=divmod(i,3)
            corner=vision.grid_px[row,col]
            across=vision.grid_px[row+1,col+1]
            x,y=(corner+.16*(across-corner)+.5)*scale+(ox,oy)
            radius=self.p(9)
            c.create_oval(x-radius,y-radius,x+radius,y+radius,fill="#12503f",outline="#acf2d4")
            c.create_text(x,y,text=str(i+1),font=("Microsoft YaHei UI",-self.p(12),"bold"),fill=WHITE)

    def restart(self):
        if self.job or self.closing or self.release_error:
            return
        self.cancel_precheck(clear=True)
        if self.stream is not None:
            self.halt.set()
            self.retire_devices()
            self.stopping=True
            self.controls()
            return
        self.data=self.shown=self.scene=None
        self.warning=self.link_note=self.route_note=""
        self.failed=False
        self.ready.set(False)
        self.xyz.config(text="—")
        self.rpy.config(text="—")
        for key,(detail,val,_) in self.rows.items():
            detail.config(text="—")
            val.config(text="等待识别",fg=MUTED)
            self.locations[key].config(text="—",fg=MUTED)
        self.meta.config(text="正在读取最新联合标定和三球参数…",fg=MUTED)
        self.cam.config(text="正在载入…",fg=MUTED)
        self.state.config(text="正在读取最新标定和模型",fg=INK)
        self.halt=Event()
        try:
            self.offsets=load_offsets(self.directory)
        except (OSError, ValueError) as exc:
            self.offsets=None
            self.meta.config(text="偏移设置无法读取",fg=RED)
            self.cam.config(text="未启动相机",fg=RED)
            self.state.config(text=str(exc),fg=RED)
            self.draw()
            self.controls()
            return
        self.draw()
        self.standby = Preparation(self.connection)
        self.device_issue = ""
        self.stream=self.io_pool.submit(self.frames)
        self.controls()

    def frames(self):
        with self.standby.timed("读取标定、模型和三球参数"):
            data = open_data(self.directory,self.model)
        vision = data[1]
        vision.set_camera_height(self.offsets.camera_height_mm)
        self.pending_height = None
        self.events.put(("data",data))
        with closing(vision.frames(lambda:self.fixed_positions)) as source:
            for scene in source:
                if self.halt.is_set():
                    return
                # 推理期间可能保存了新高度。发布和清空共用锁，不让旧帧重新进入预检。
                with self.scene_lock:
                    if self.pending_height is not None:
                        vision.set_camera_height(self.pending_height)
                        self.pending_height = None
                        continue
                    self.scene=scene

    def loaded(self,data):
        self.data=data
        home,vision,profiles=data
        s=vision.session
        self.xyz.config(text="X %.2f    Y %.2f    Z %.3f" % tuple(home["actual_position"][:3]))
        self.rpy.config(text="姿态 %.2f° / %.2f° / %.2f°    ·    工具 %d / 用户 %d" % (*home["actual_position"][3:],*frame(home)))
        saved_at = s.saved_at[:19].replace("T", " ")
        if confirmed_over_limit(s.result):
            self.meta.config(text=f"联合标定   {saved_at}    超限已确认    "
                                  f"最大拟合误差 {s.result['max_mm']:.3f} mm    "
                                  f"右下验证误差 {s.result['check_mm']:.3f} mm",fg=GOLD)
        else:
            self.meta.config(text=f"联合标定   {saved_at}     验证误差 {s.result['check_mm']:.3f} mm",fg=MUTED)
        self.show_heights()
        self.cam.config(text="正在连接 FF-Camera")
        self.state.config(text="等待操作    ·    启动不会自动回位",fg=INK)
        self.draw()

    def show_heights(self):
        profiles = self.data[2]
        for k,p in profiles.items():
            z = pick_z(profiles, k, self.offsets)
            drive = CLOSING_DRIVE[k]
            self.rows[k][0].config(text=f"抓取 Z {z:.3f} mm  力矩上限 {drive}\n三指反馈   "+
                                   " / ".join(f"{n:g}°" for n in p.angles_deg))

    def apply_offsets(self, offsets):
        if self.job or self.stopping or self.closing or not self.data:
            raise ValueError("任务或标定状态已改变，请重新打开设置。")
        if load_offsets(self.directory) != self.offsets:
            raise ValueError("偏移设置已在外部变化，请关闭设置并重新读取。")
        if not isinstance(offsets, Corrections):
            offsets = Corrections(offsets, self.offsets.camera_height_mm,
                                  self.offsets.finger_yaw_deg, self.offsets.tip_floor_mm)
        save_offsets(self.directory, offsets)
        self.cancel_precheck(clear=True)
        height_changed = offsets.camera_height_mm != self.offsets.camera_height_mm
        self.offsets = offsets
        self.ready.set(False)
        if height_changed:
            with self.scene_lock:
                self.pending_height = offsets.camera_height_mm
                self.scene = self.shown = None
            if self.warning.startswith("自动预检"):
                self.warning = ""
            self.draw()
        self.show_heights()
        self.state.config(text="抓取偏移已保存，下次抓球使用新设置。",fg=GREEN)
        self.controls()

    def offset_editor(self):
        if self.job or self.stopping or self.closing or not self.data:
            return
        self.ready.set(False)
        self.controls()
        p = self.p
        panel = tk.Toplevel(self.root, bg=WHITE)
        panel.withdraw()
        panel.title("抓取偏移")
        panel.transient(self.root)
        panel.resizable(False, False)
        body = tk.Frame(panel, bg=WHITE)
        body.pack(padx=p(24), pady=p(20))
        tabs = tk.Frame(body,bg=WHITE)
        tabs.pack(fill="x",pady=(0,p(16)))
        buttons = {}
        for col,(name,label) in enumerate(BALLS.items()):
            tabs.columnconfigure(col,weight=1,uniform="tabs")
            btn = self.button(tabs,label,lambda k=name:choose(k))
            btn.grid(row=0,column=col,sticky="ew",padx=(p(8) if col else 0,0))
            buttons[name] = btn
        self.label(body,"水平右移量   ·   mm",17,INK,True).pack(fill="x")
        self.label(body,"在球心修正后叠加每格的手动偏移，正数向右，负数向左。",13,MUTED).pack(
            fill="x",pady=(p(4),p(10)))
        grid = tk.Frame(body,bg=WHITE)
        grid.pack(fill="x")
        entries = []
        def input_box(parent):
            return tk.Entry(parent,width=8,fg=INK,bg=WHITE,justify="center",relief="flat",
                            font=("Microsoft YaHei UI",-p(17),"bold"),highlightthickness=1,
                            highlightbackground="#cad6ea",highlightcolor=BLUE)
        for i in range(9):
            row,col = divmod(i,3)
            grid.columnconfigure(col,weight=1,uniform="cells")
            tile = rounded_frame(grid,"#eaf3ff",p(14))
            tile.grid(row=row,column=col,sticky="nsew",padx=(p(8) if col else 0,0),pady=(0,p(8)))
            self.label(tile,str(i+1),16,BLUE,True).pack(side="left",padx=(p(12),p(8)))
            box = input_box(tile)
            box.pack(side="left",fill="x",expand=True,padx=(0,p(12)),pady=p(10),ipady=p(5))
            entries.append(box)
        height = tk.Frame(body,bg=WHITE)
        height.pack(fill="x",pady=(p(6),p(4)))
        self.label(height,"高度下调  mm",14,INK,True).pack(side="left")
        zbox = input_box(height)
        zbox.pack(side="left",padx=p(10),ipady=p(4))
        zlabel = self.label(height,"",15,GREEN,True)
        zlabel.pack(side="right")
        self.label(body,"高度对本球九格通用。填 0 沿用标定高度，负数向上。",13,MUTED).pack(fill="x",pady=p(4))
        info = self.label(body,"",13,MUTED,wraplength=p(505))
        info.pack(fill="x",pady=(0,p(14)))
        footer = tk.Frame(body,bg=WHITE)
        footer.pack(fill="x")

        # 每个球独立保留九格输入和高度，切换标签不提交，也不丢失修改。
        def numbers(item):
            return (*item.right_mm,item.down_mm)
        fields = {name: [tk.StringVar(master=panel,value=f"{n:g}") for n in numbers(item)]
                  for name,item in self.offsets.items()}
        selected = "baseball"

        def choose(name):
            nonlocal selected
            selected = name
            for key,btn in buttons.items():
                btn.config(bg=BLUE if key==name else TINT,fg=WHITE if key==name else BLUE)
            for box,var in zip((*entries,zbox),fields[name]):
                box.config(textvariable=var)
            preview()

        def reset():
            for var,value in zip(fields[selected],numbers(DEFAULTS[selected])):
                var.set(f"{value:g}")

        def preview(*_):
            values = {}
            error = ""
            for name,variables in fields.items():
                try:
                    row = [float(var.get()) for var in variables]
                except ValueError:
                    error = error or f"{BALLS[name]}的九格和高度都需要填写数字。"
                    continue
                try:
                    # 旧界面只编辑偏移，保留正式界面为本球设置的手指跟随偏差。
                    item = Offset(tuple(row[:9]),row[9],self.offsets[name].close_max_lead)
                    z = self.data[2][name].z_mm - item.down_mm
                    if z <= 0:
                        raise ValueError("抓取 Z 必须大于零。")
                    values[name] = item
                except ValueError as exc:
                    error = error or f"{BALLS[name]}  {exc}"
            zlabel.config(text=f"抓取 Z   {pick_z(self.data[2],selected,values):.3f} mm" if selected in values else "抓取 Z   —")
            info.config(text=error or f"水平 ±{MAX_RIGHT} mm，高度 ±{MAX_DOWN} mm。切换球种可保留编辑，保存后立即生效。",
                        fg=RED if error else MUTED)
            save.config(state="disabled" if error else "normal")
            return None if error else MappingProxyType(values)

        def commit():
            offsets = preview()
            if offsets is None:
                return
            try:
                self.apply_offsets(offsets)
            except (OSError, ValueError) as exc:
                messagebox.showerror("偏移未保存", str(exc), parent=panel)
                return
            panel.destroy()

        self.button(footer,"恢复本球默认值",reset).pack(side="left")
        save = self.button(footer,"保存并应用",commit,True)
        save.pack(side="right")
        self.button(footer,"取消",panel.destroy).pack(side="right",padx=p(8))
        for row in fields.values():
            for var in row:
                var.trace_add("write",preview)
        choose(selected)
        panel.bind("<Escape>", lambda _:panel.destroy())
        panel.update_idletasks()
        x = self.root.winfo_rootx() + (self.root.winfo_width()-panel.winfo_reqwidth())//2
        y = self.root.winfo_rooty() + (self.root.winfo_height()-panel.winfo_reqheight())//2
        panel.geometry(f"+{max(0,x)}+{max(0,y)}")
        panel.deiconify()
        panel.grab_set()

    def controls(self):
        idle=not self.job and not self.stopping and not self.closing and not self.release_error
        def setbtn(btn,ok,hot=False):
            bg = (BLUE if hot else TINT) if ok else "#e9eef6"
            btn.config(state="normal" if ok else "disabled",bg=bg)
        for btn in (self.calibrate,self.reload):
            setbtn(btn,idle)
        valid_settings = settings_ready(self, idle)
        arm_ok = both_ok = True
        if self.standby is not None and idle:
            arm_ok, both_ok, _, _ = self.standby.status()
        setbtn(self.record,idle and self.data)
        setbtn(self.edit_offsets,idle and self.data)
        self.cancel_btn.config(state="normal" if self.job else "disabled",bg=RED if self.job else "#f8e8e6",
                               fg=WHITE,disabledforeground="#a37c78")
        current=self.shown
        fresh=current is not None and 0 <= monotonic()-current.at <= FRESH
        locked=current is not None and current.locked
        can_run=idle and bool(self.data) and fresh and not locked
        if not can_run and not (self.checking and fresh and not locked and not self.closing):
            self.ready.set(False)
        self.arm_check.config(state="normal" if can_run else "disabled")
        enabled=can_run and self.ready.get() and valid_settings
        setbtn(self.go_home,enabled and arm_ok)
        enabled=enabled and both_ok
        prompts=[]
        for key,(_,val,btn) in self.rows.items():
            ball=current.balls.get(key) if current else None
            valid=False
            if ball and fresh:
                if not locked:
                    try:
                        single_target(current,key)
                        valid=True
                    except ValueError as exc:
                        if ball.stable and ball.inside:
                            prompts.append(BALLS[key]+"  "+str(exc))
                self.locations[key].config(text=f"第 {ball.cell} 格" if ball.inside else "格外",
                                           fg=BLUE if valid or locked else GOLD)
                label=("已锁定" if locked else "稳定" if valid else "区外" if not ball.inside else "待检查")
                val.config(text=f"{label}   X {ball.table_xy[0]:.1f}   Y {ball.table_xy[1]:.1f}",fg=BLUE if locked else GREEN if valid else GOLD)
            else:
                self.locations[key].config(text="—",fg=MUTED)
                val.config(text="未识别",fg=MUTED)
            setbtn(btn,enabled and valid,True)
        try:
            auto_ok = enabled and bool(available(current))
        except ValueError:
            auto_ok = False
        setbtn(self.precheck_btn,auto_ok and self.standby is not None and not self.failed)
        setbtn(self.auto_btn,auto_ok,True)
        issue=self.device_issue or self.warning or (current.issues[0] if current and current.issues else "") or (prompts[0] if prompts else "")
        self.route.config(text=self.route_note or
                          (offset_note(self.offsets, current.balls if fresh else None) if self.offsets else "偏移设置无效"))
        if self.link_note:
            self.tip.config(text=self.link_note,fg=GOLD if self.link_note.startswith("通信暂停") else GREEN)
        else:
            hint = ("本轮球位已锁定，预览画面不会改变抓取目标。完成后重新识别。" if locked else
                    "单抓不避让其他球。自动抓取只检查相邻格的球。请确认路径畅通。")
            self.tip.config(text=issue or hint,fg=GOLD if issue else MUTED)

    def record_home(self):
        if self.job or self.closing or self.stopping or not self.data:
            return
        self.cancel_precheck(clear=True)
        self.ready.set(False)
        self.failed=False
        self.route_note=""
        self.recording=True
        self.cancel=Event()
        self.state.config(text="只读采样中    ·    保持机械臂静止，等待读取五次反馈",fg=BLUE)
        self.job=self.pool.submit(measure_home,self.data[0],self.data[2],self.cancel)
        self.controls()

    def finish_record(self, new):
        if self.cancel.is_set() or self.closing:
            return "未更改初始位置。"
        xyz="X %.3f    Y %.3f    Z %.3f mm" % tuple(new["actual_position"][:3])
        rpy="姿态 %.3f° / %.3f° / %.3f°" % tuple(new["actual_position"][3:])
        if not messagebox.askyesno("记录当前初始位",xyz+"\n"+rpy+"\n\n保存此位置和姿态作为回位、放球目标？\n抓球高度按路径规划，允许高于初始位。原记录保留，设备不会移动。",
                                   default="no",parent=self.root):
            return "已取消，仍沿用原初始位置。"
        old,vision,profiles=self.data
        vision.session.check()
        save_home(self.directory, old, new)
        self.loaded((new,vision,profiles))
        return "已保存新的初始位置和放球姿态。"

    def speeds(self):
        return read_speeds(self)

    def prepare_devices(self):
        home, _, profiles = self.data
        self.standby.start(home, profiles[ORDER[0]], self.pool, self.io_pool)
        self.device_issue = ""
        self.prep_note.config(text="正在连接机械臂和灵巧手", fg=BLUE)

    def retire_devices(self):
        if self.standby and self.cleaning is None:
            self.standby.cancel.set()
            self.cleaning = self.io_pool.submit(self.standby.close)

    def cancel_precheck(self, *, clear=False):
        self.checked_speeds = None
        if self.preparing is not None:
            self.prep_cancel.set()
            self.preparing.cancel()
        self.attempted = None
        if clear:
            self.routes = {}
        self.prep_note.config(text="等待球位稳定",fg=MUTED)

    def precheck(self):
        # 同一时刻最多一个预检。点击自动抓取可直接接管正在生成的路线。
        if self.preparing is not None:
            if not self.preparing.done():
                return
            job, self.preparing = self.preparing, None
            if not self.prep_cancel.is_set():
                try:
                    self.routes = job.result()
                except Exception as exc:
                    self.warning = f"自动预检    {exc}"
                else:
                    self.attempted = None
                    if self.warning.startswith("自动预检"):
                        self.warning = ""
        if (not self.stream or self.stream.done() or self.closing or self.stopping
                or self.job or not self.data):
            return
        if self.checked_speeds is not None:
            if self._still_ready():
                self.standby.poll(self.data[0], self.pool)
                return
            self._invalidate_check()
            return
        summary = "等待球位稳定"
        if self.standby:
            if not self.failed:
                self.standby.poll(self.data[0], self.pool)
            arm_ok, ready, summary, self.device_issue = self.standby.status()
            if not arm_ok or not self.standby.arm_job.result() or self.device_issue:
                self.prep_note.config(text=summary, fg=GOLD if arm_ok or self.device_issue else BLUE)
                return
            if self.failed:
                self.prep_note.config(text="上次任务未完成  ·  请回位或重新读取",fg=GOLD)
                return
        else:
            ready = True
        if not settings_valid(self):
            self.prep_note.config(text="请先修正运动参数",fg=GOLD)
            return
        scene = self.shown
        try:
            names = available(scene) if scene and not scene.locked else ()
        except ValueError:
            names = ()
        if not names:
            self.prep_note.config(text=summary,fg=GOLD if self.device_issue else MUTED)
            return
        if isinstance(self.routes,Forecast) and self.routes.speeds != self.speeds()[:2]:
            self.routes = {}
            self.attempted = None
        if ((isinstance(self.routes,Forecast) and same_positions(self.routes.positions,scene))
                or all(k in self.routes and self.routes[k].covers_scene(scene) for k in names)):
            if ready:
                note = f"抓取准备就绪  ·  已预检 {len(names)} 个球"
                if isinstance(self.routes,Forecast):
                    first = len(self.routes)
                    note = f"自动预检  ·  已找到 {first} 个可先抓的球，共 {len(names)} 个球"
                self.prep_note.config(text=note,fg=GREEN)
            else:
                self.prep_note.config(text=summary,fg=GOLD if self.device_issue else BLUE)
            return
        if self.attempted and same_positions(self.attempted, scene):
            self.prep_note.config(text="预检未通过  ·  点击自动抓取时复核",fg=GOLD)
            return
        self.attempted = scene_positions(scene)
        home, vision, profiles = self.data
        self.prep_cancel = Event()
        task = Automatic(self.directory, home, vision.session, profiles, self.speeds(),
                         self.prep_cancel, lambda _:None, lambda:self.scene, connection=self.connection,
                         offsets=self.offsets, standby=self.standby)
        self.prep_note.config(text=f"正在预检 {len(names)} 个球的往返路径",fg=BLUE)
        # 待机先拿到可执行首球。运动前检查只补齐所选顺序，其余现场变化在抓放期间并行计算。
        task.first_only = True
        self.prep_task = task
        self.preparing = self.pool.submit(task.prepare, scene, self.routes)

    def _invalidate_check(self):
        self.checked_speeds = None
        self.ready.set(False)
        self.state.config(text="现场或设置已变化，请重新检查。",fg=GOLD)
        self.prep_note.config(text="运动前检查已失效",fg=GOLD)
        self.controls()

    def _still_ready(self):
        if (not self.standby or not self.standby.status()[1] or not self.standby.hand.opened()
                or not settings_valid(self) or self.checked_speeds != self.speeds()
                or not isinstance(self.routes,Forecast) or self.scene is None):
            return False
        try:
            return bool(available(self.scene)) and same_positions(self.routes.positions,self.scene)
        except ValueError:
            return False

    def check_before_motion(self):
        self.begin("precheck")

    def begin(self, key):
        checking = key=="precheck"
        deadline = monotonic() + ROUND_SECONDS if key=="auto" else None
        clicked = perf_counter()
        if self.job or self.closing or self.stopping or not self.ready.get() or not self.data:
            return
        if self.shown is None or self.shown.locked or not 0 <= monotonic()-self.shown.at <= FRESH:
            self.controls()
            return
        if not settings_valid(self):
            self.state.config(text="运动参数未通过检查，请核对输入。",fg=RED)
            return
        if self.standby:
            arm_ok, ready, detail, error = self.standby.status()
            if not (ready if key else arm_ok):
                self.state.config(text=error or detail,fg=GOLD)
                return
        if key=="auto" and self.checked_speeds is not None and not self._still_ready():
            self._invalidate_check()
            return
        if checking and (not self.standby or self.failed):
            self.state.config(text="请先回位或重新读取。",fg=GOLD)
            return
        home,vision,profiles=self.data
        selected=None
        auto = checking or key=="auto"
        if key:
            try:
                if load_offsets(self.directory) != self.offsets:
                    raise ValueError("偏移设置已变更，请重新读取后再抓取。")
                if auto:
                    if not available(self.shown):
                        raise ValueError("请等待格内球位稳定。")
                else:
                    selected=single_target(self.shown,key)
            except (OSError, ValueError) as exc:
                self.state.config(text=str(exc),fg=RED)
                return
        self.checking = checking
        self.checked_speeds = None
        if not checking:
            self.ready.set(False)
        self.failed=False
        pending = None
        if auto and self.preparing is not None and not self.prep_cancel.is_set():
            if checking:
                self.prep_task.first_only = True
            else:
                self.prep_task.deadline = deadline
            pending, self.preparing = self.preparing, None
            self.cancel = self.prep_cancel
        else:
            self.cancel=Event()
            if not auto:
                self.cancel_precheck()
        self.last_ui=monotonic()
        self.warning=self.link_note=""
        self.route_note=("运动前检查    ·    三指将张开，机械臂不动" if checking else
                         "自动抓取    ·    按球位和剩余时间选序" if auto else
                         f"{BALLS[key]}   ·   第 {selected.cell} 格   ·   {horizontal(self.offsets[key].right(selected.cell))}"
                         f"   ·   抓取 Z {pick_z(profiles,key,self.offsets):.3f} mm     下降抓取  →  抬起  →  回位放球"
                         if key else "回到初始位置    ·    保持当前三指开合")
        self.state.config(text="正在检查路径和高度…",fg=BLUE)
        speeds = self.speeds()
        self.active_log = None if checking else RunLog(LOG_DIR, BALLS.get(key,""), selected.cell if selected else None,
                                 speeds, clicked=clicked, on_error=self.log_error, automatic=auto)
        if self.active_log is not None and pending is not None and not pending.done():
            self.active_log.step("等候后台路径预检完成")
        task_type = Automatic if auto else Task
        task=task_type(self.directory,home,vision.session,profiles,speeds,
                  self.cancel,self.report,lambda:self.scene,connection=self.connection,lock_view=self.lock_view,
                  offsets=self.offsets,log=self.active_log,standby=self.standby)
        if checking:
            self.check_progress = (0,0,"接收首球预检" if pending is not None else "确认现场")
            task.progress = lambda done,total,label: self.events.put(("check_progress",(done,total,label)))
            self.prep_note.config(text="检查时会张开三指，机械臂不动  ·  Esc 停止",fg=BLUE)
            self.auto_deadline = None
            self.check_speeds = speeds
            self.job=self.pool.submit(task.check_before_motion,self.routes,pending)
        elif auto:
            self.prep_note.config(text="本轮自动抓取中  ·  Esc 停止",fg=BLUE)
            task.deadline = self.auto_deadline = deadline
            self.job=self.pool.submit(task.automatic,self.routes,pending)
            self.routes = {}
        else:
            self.job=(self.pool.submit(task.pick,key,selected) if key else self.pool.submit(task.home_only))
        Thread(target=self.watch,args=(self.job,self.cancel,self.active_log),daemon=True).start()
        self.controls()

    def log_error(self, message):
        self.events.put(("log_error",message))

    def open_logs(self):
        if self.log_issue:
            messagebox.showwarning("日志未保存",self.log_issue,parent=self.root)
            self.log_issue = ""
            self.logs_btn.config(text="运行日志  ↗",fg=BLUE)
        try:
            LOG_DIR.mkdir(parents=True,exist_ok=True)
            os.startfile(str(LOG_DIR))
        except OSError as exc:
            messagebox.showerror("无法打开运行日志",str(exc),parent=self.root)

    def lock_view(self,balls):
        self.fixed_positions=balls

    def report(self,msg):
        self.events.put(("report",msg))

    def watch(self,job,cancel,log):
        # 画面长时间失效或窗口失去响应时，独立请求停止后续指令。
        while not job.done() and not cancel.wait(.05):
            now=monotonic()
            scene=self.scene
            if now-self.last_ui>1.5 or scene is None or now-scene.at>1.5:
                reason = "界面或相机中断，已请求停止。"
                self.events.put(("watch",reason))
                cancel.set()
                if log is not None:
                    log.event("请求停止", reason)
                return

    def stop(self):
        if self.job:
            self.cancel.set()
            if self.active_log is not None:
                self.active_log.event("请求停止","关闭窗口" if self.closing else "手动停止")
            self.link_note=""
            self.state.config(text="已请求停止，等待控制器反馈",fg=RED)
            self.controls()

    def calibration(self):
        if self.job or self.closing or self.release_error:
            return
        self.cancel_precheck(clear=True)
        if self.stream:
            self.open_cal=True
            self.restart()
        else:
            self.launch_cal()

    def launch_cal(self):
        self.open_cal=False
        self.ready.set(False)
        self.shown=self.scene=self.data=None
        self.cam.config(text="已释放相机")
        self.state.config(text="完成联合标定后点「重新读取」恢复识别",fg=BLUE)
        self.draw()
        self.controls()
        try:
            self.connection.close()
            if FROZEN:
                os.startfile(str(HOME / "棋盘格与机械臂标定.exe"))
            else:
                entry = (HERE.parent / "一体标定源码" / "integrated_app.py").resolve(strict=True)
                subprocess.Popen([sys.executable, str(entry)])
        except (OSError,RuntimeError) as exc:
            self.state.config(text=str(exc),fg=RED)

    def tick(self):
        self.last_ui=monotonic()
        update=False
        self.precheck()
        while not self.events.empty():
            kind,obj=self.events.get_nowait()
            if kind=="data":
                if not self.closing and not self.stopping:
                    self.loaded(obj)
                    self.prepare_devices()
                    update=True
            elif kind=="log_error":
                self.log_issue=obj
                self.logs_btn.config(text="日志未保存  ↗",fg=RED)
            elif self.job:
                update=True
                if kind=="watch":
                    self.warning=obj
                    self.link_note=""
                    self.state.config(text=obj,fg=RED)
                elif not self.cancel.is_set():
                    if kind=="check_progress":
                        if self.checking:
                            self.check_progress=obj
                            done,total,label=obj
                            self.state.config(text=f"运动前检查    {done}/{total}    {label}",fg=BLUE)
                    elif obj.startswith("自动选序"):
                        self.route_note=obj
                    elif obj.startswith(("通信暂停","通信恢复")):
                        self.link_note=obj
                    else:
                        if self.link_note.startswith("通信恢复"):
                            self.link_note=""
                        self.state.config(text=obj,fg=BLUE)
        if self.job and self.job.done():
            try:
                msg=self.job.result()
                if self.checking:
                    if self.cancel.is_set() or self.closing or self.stopping:
                        raise InterruptedError("运动前检查已停止。")
                    self.routes = msg
                    self.checked_speeds = self.check_speeds
                    if not self._still_ready():
                        raise ValueError("球位、设置或设备已变化，请重新检查。")
                    msg = "运动前检查通过，三指已张开。"
                elif self.recording:
                    msg=self.finish_record(msg)
                self.state.config(text=msg,fg=GOLD if isinstance(msg, UnconfirmedReturn) else GREEN)
            except Exception as exc:
                if self.checking:
                    self.checked_speeds = None
                    self.ready.set(False)
                    self.state.config(text=f"检查未通过    {exc}",fg=RED)
                else:
                    self.failed=True
                    self.state.config(text=f"已中止    {exc}",fg=RED)
            self.fixed_positions=None
            self.link_note=self.route_note=""
            self.auto_deadline = None
            self.job=None
            self.active_log=None
            self.attempted=None
            if self.checked_speeds is not None:
                note = "首球已就绪，放球后重算  ·  可点击自动抓取" if self.routes.recheck_after_release else "全部路线已就绪  ·  可点击自动抓取"
                self.prep_note.config(text=note,fg=GREEN)
            else:
                self.prep_note.config(text="等待球位稳定",fg=MUTED)
            if not self.checking and self.standby and not self.closing and not self.stopping and not self.failed:
                self.prepare_devices()
            self.checking=False
            self.recording=False
            update=True
        if self.stream and self.stream.done() and self.job and not self.cancel.is_set():
            self.stop()
        if self.stream and self.stream.done() and self.preparing is None and not self.job:
            self.retire_devices()
            if self.cleaning is not None and not self.cleaning.done():
                self.root.after(50,self.tick)
                return
            if self.cleaning is not None:
                try:
                    self.cleaning.result()
                except Exception as exc:
                    self.release_error=f"灵巧手连接未正常释放，请检查设备并关闭软件。{exc}"
                    self.state.config(text=self.release_error,fg=RED)
                    self.prep_note.config(text="连接释放失败",fg=RED)
                    self.stopping=self.open_cal=False
                self.standby=self.cleaning=None
            error=self.stream.exception()
            self.stream=None
            self.shown=self.scene=None
            self.cam.config(text="无实时画面",fg=RED)
            self.draw()
            update=True
            if self.stopping:
                self.stopping=False
                if not self.closing:
                    if self.open_cal:
                        self.launch_cal()
                    else:
                        self.restart()
            elif error and not self.release_error:
                self.warning=str(error)
                if not self.failed:
                    self.state.config(text="读取失败，请核对提示并重新读取。",fg=RED)
                if not self.data:
                    self.meta.config(text="标定或模型无法读取")
                self.stop()
        if self.closing and not self.job and not self.stream and self.preparing is None:
            self.pool.shutdown(wait=False,cancel_futures=True)
            self.io_pool.shutdown(wait=False,cancel_futures=True)
            try:
                self.connection.close()
            except RuntimeError as exc:
                messagebox.showerror("关闭连接失败",str(exc),parent=self.root)
            self.root.destroy()
            return
        if self.scene is not None and self.data and not self.stopping:
            if monotonic()-self.scene.at>FRESH:
                if self.shown:
                    self.shown=None
                    self.cam.config(text="画面已过期",fg=RED)
                    self.draw()
                    update=True
            elif self.scene is not self.shown:
                self.shown=self.scene
                self.cam.config(text="●  FF-Camera    1280 × 720",fg=GREEN)
                self.draw()
                update=True
        if update:
            self.controls()
        self.root.after(50,self.tick)

    def close(self):
        self.closing=True
        self.stop()
        self.cancel_precheck()
        self.halt.set()
        if not self.job:
            self.retire_devices()
        self.controls()


if __name__=="__main__":
    ctypes.windll.user32.SetProcessDPIAware()
    cv.setNumThreads(2)
    win=tk.Tk()
    win.withdraw()
    # 整台电脑只开一个控制窗口，避免两个抓球任务争用设备。
    kernel=ctypes.WinDLL("kernel32",use_last_error=True)
    kernel.CreateMutexW.argtypes=[ctypes.c_void_p,ctypes.c_int,ctypes.c_wchar_p]
    kernel.CreateMutexW.restype=ctypes.c_void_p
    lock=kernel.CreateMutexW(None,False,"Local\\JakaVisionGrasping")
    if not lock or ctypes.get_last_error()==183:
        messagebox.showerror("智能抓球","已有抓球窗口或无法独占控制，请检查。",parent=win)
        win.destroy()
    else:
        Console(win)
        win.deiconify()
        win.mainloop()
