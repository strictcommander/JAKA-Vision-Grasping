"""棋盘格、三指中心联合标定和误差复核共用同一台相机、同一批文件。"""
from contextlib import closing
import ctypes
import os
from pathlib import Path
import sys
from threading import Event
from time import monotonic
import tkinter as tk

import cv2 as cv
from PIL import Image, ImageTk

HOME = Path(sys.executable).parent if getattr(sys, "frozen", False) else Path(__file__).resolve().parents[2]
if not getattr(sys, "frozen", False):
    sys.path[:0] = [str(HOME / "源码" / name) for name in ("台面标定源码", "联合标定源码")]

from acquire import camera_frames, capture_table
from joint_app import App, BG, BLUE, DIM, GREEN, INK, RED, RULE, TINT, WHITE
from plane import COLS, ROWS, CELL_MM, SIZE, calibrate, draw_grid, load_result, save_result
from registration import latest_plane, read_image
from report_view import render

AMBER = "#9b5000"


def display_time(folder):
    k = folder.name
    return f"{k[:4]}-{k[4:6]}-{k[6:8]}  {k[9:11]}:{k[11:13]}:{k[13:15]}"


def measure(frame):
    if frame is None:
        frame = capture_table()
    return frame, calibrate(frame)


class IntegratedApp(App):
    def __init__(self, root, directory):
        self.page = None
        self.board = self.board_path = self.saved_image = None
        self.preview = self.packet = self.calculation = None
        self.stop_preview = Event()
        self.wait_page = self.image_bounds = None
        super().__init__(root, directory)
        root.title("棋盘格与机械臂标定")
        self.switch(2 if self.session and self.session.result else 1 if self.session else 0)

    def layout(self):
        p = self.p
        bar = tk.Frame(self.root, bg=WHITE)
        bar.pack(fill="x")
        logo = tk.Canvas(bar, width=p(31), height=p(31), bg=WHITE, highlightthickness=0)
        logo.pack(side="left", padx=(p(22), p(10)), pady=p(16))
        for i in range(3):
            for j in range(3):
                logo.create_rectangle(p(i*11),p(j*11),p(i*11+9),p(j*11+9),width=0,
                                      fill=GREEN if i == j == 1 else BLUE if (i+j)%2 == 0 else "#c5d8ff")
        self.text(bar, "桌面联合标定", 21, INK, True).pack(side="left", padx=(0,p(23)))
        self.tabs = []
        for i, title in enumerate(("01   棋盘格标定", "02   机械臂对点", "03   误差复核")):
            btn = self.button(bar, title, lambda k=i: self.switch(k))
            btn.pack(side="left", padx=p(2))
            self.tabs.append(btn)
        self.open_btn = self.button(bar, "打开记录 ↗", self.open_folder)
        self.new_btn = self.button(bar, "重新对点", self.new)
        self.reload_btn = self.button(bar, "重新读取", self.reload)
        for btn in (self.open_btn,self.reload_btn):
            btn.pack(side="right", padx=(0, p(15 if btn == self.open_btn else 6)))
        self.pages = [tk.Frame(self.root, bg=BG) for _ in range(3)]
        self.build_workspace(self.pages[1])
        self.board_layout(self.pages[0])
        self.report_body = self.pages[2]

    def board_layout(self, parent):
        p = self.p
        left = tk.Frame(parent, width=p(320), bg=WHITE)
        left.pack(side="left", fill="y", padx=(p(18),0), pady=p(17))
        left.pack_propagate(False)
        col = tk.Frame(left, bg=WHITE)
        col.pack(fill="both", expand=True, padx=p(20), pady=p(21))
        self.text(col, "台面坐标系", 19, INK, True).pack(fill="x")
        self.text(col, f"内角点 {COLS} × {ROWS}    方格边长 {CELL_MM:g} mm", 14, DIM).pack(fill="x",pady=(p(12),p(4)))
        self.text(col, "左下内角点为原点，X 向右，Y 向上。", 14, DIM).pack(fill="x")
        self.live_btn = self.button(col,"打开实时预览",self.toggle_preview)
        self.live_btn.pack(fill="x",pady=(p(20),p(9)))
        self.cal_btn = self.button(col,"一键标定",self.calibrate_board, True)
        self.cal_btn.config(pady=p(13),font=self.font(17, True))
        self.cal_btn.pack(fill="x")
        self.text(col, "一键标定成功后覆盖旧标定，需要重新对点。三球抓取参数不变。",
                  13, AMBER, wraplength=p(275)).pack(fill="x",pady=p(12))
        tk.Frame(col, bg=RULE, height=1).pack(fill="x")
        self.board_state = self.text(col, "", 16, GREEN, True)
        self.board_state.pack(fill="x",pady=(p(14),p(7)))
        self.board_details = self.text(col,"",14,DIM)
        self.board_details.pack(fill="x")
        self.next_btn = self.button(col, "查看机械臂对点   →",lambda: self.switch(1))
        self.next_btn.pack(side="bottom",fill="x")
        self.board_message = self.text(col, "", 14, INK, wraplength=p(272))
        self.board_message.pack(fill="x",pady=p(12))
        body = tk.Frame(parent, bg=WHITE)
        body.pack(fill="both",expand=True,padx=p(18),pady=p(17))
        header = tk.Frame(body,bg=WHITE)
        header.pack(fill="x",padx=p(17),pady=p(17))
        self.source_name = self.text(header,"",16,INK,True)
        self.source_name.pack(side="left")
        self.overlay = tk.BooleanVar(value=True)
        self.check_grid = tk.Checkbutton(header,variable=self.overlay,text="显示原点和标定点",
                                         bg=WHITE,activebackground=WHITE,fg=INK,font=self.font(13))
        self.check_grid.pack(side="right")
        self.readout = self.text(body,"",14,INK,True)
        self.readout.pack(side="bottom",fill="x",padx=p(17),pady=p(14))
        self.screen = tk.Canvas(body,bg="#eaf0f8",highlightthickness=0,cursor="crosshair")
        self.screen.pack(fill="both",expand=True,padx=p(17))
        self.screen.bind("<Configure>",lambda e:self.render_board())
        self.screen.bind("<Motion>",self.mouse)
        self.screen.bind("<Leave>",lambda e:self.prompt())

    def prompt(self):
        self.readout.config(text="移动鼠标查看桌面坐标" if self.board else "请横放棋盘格，完整露出 54 个内角点。")

    def mouse(self,event):
        if not self.board or not self.image_bounds:
            return
        x,y,w,h = self.image_bounds
        if not (x <= event.x < x+w and y <= event.y < y+h):
            self.prompt()
            return
        u = max(0,(event.x-x+.5)*SIZE[0]/w-.5)
        v = max(0,(event.y-y+.5)*SIZE[1]/h-.5)
        xy = self.board.at(u,v)
        if xy is None:
            self.prompt()
            return
        line = "桌面    X %.2f    Y %.2f mm" % xy
        if self.session and self.session.result:
            _, arm = self.session.project(u,v)
            line += "     →     工具点（中心朝向）   %.2f / %.2f mm" % tuple(arm)
        if not self.board.inside(*xy):
            line += "    ·    棋盘外推"
        self.readout.config(text=line)

    def nav(self):
        free = self.work is None and self.calculation is None and self.wait_page is None
        for k,btn in enumerate(self.tabs):
            ok = free and (k == 0 or self.session is not None)
            btn.config(state="normal" if ok else "disabled",bg=TINT if k == self.page else WHITE,
                       fg=BLUE if k == self.page else DIM)
        self.new_btn.pack_forget()
        if self.page == 1:
            self.new_btn.pack(side="right",padx=(0,self.p(6)))
        self.reload_btn.config(state="normal" if free and not self.preview else "disabled")
        self.open_btn.config(state="normal" if self.directory.is_dir() else "disabled")
        self.live_btn.config(state="normal" if free else "disabled",
                             text="关闭实时预览" if self.preview else "打开实时预览")
        self.cal_btn.config(state="normal" if free else "disabled",text="标定中…" if self.calculation else "一键标定")
        self.check_grid.config(state="normal" if self.preview and self.board else "disabled")
        self.next_btn.config(state="normal" if free and self.session else "disabled")

    def switch(self, page):
        if self.work or self.calculation or self.wait_page is not None:
            return
        if self.preview:
            if page != 0:
                self.wait_page = page
                self.stop_preview.set()
                self.nav()
            return
        if page != 0 and self.session is None:
            return
        if self.page is not None:
            self.pages[self.page].pack_forget()
        self.page = page
        self.pages[page].pack(fill="both",expand=True)
        if page == 0:
            self.render_board()
        elif page == 2:
            self.report()
        self.nav()

    def reload(self):
        if self.work or self.calculation or self.preview:
            return
        self.session = self.board = self.board_path = self.saved_image = None
        try:
            if not any(self.directory.glob("*/calibration.yaml")):
                self.refresh()
                self.board_message.config(text="首次使用请放好棋盘格，点击一键标定。",fg=DIM)
            else:
                self.board_path = latest_plane(self.directory)
                self.board = load_result(self.board_path)
                self.saved_image = read_image(self.board_path / "board_calibrated.png")
                super().reload()
                if self.session is None:
                    raise ValueError(self.hint["text"])
                self.board_message.config(text="相机和桌面位置未变时，可以直接沿用本组结果。",fg=GREEN)
        except Exception as exc:
            self.session = None
            self.refresh()
            self.board_message.config(text=str(exc),fg=RED)
        if self.page is not None:
            self.switch(self.page if self.session else 0)

    def refresh(self):
        super().refresh()
        if self.board:
            self.board_state.config(text="已载入棋盘格标定",fg=GREEN)
            self.board_details.config(text=(f"{display_time(self.board_path)}\n"
                f"内角点    {COLS*ROWS} / {COLS*ROWS}\n"
                f"均方根误差    {self.board.rms:.3f} mm\n最大误差       {self.board.peak:.3f} mm"))
        else:
            self.board_state.config(text="未载入台面标定",fg=DIM)
            self.board_details.config(text="")
        self.prompt()
        self.nav()

    def open_folder(self):
        if self.page == 0 and self.board_path:
            os.startfile(str(self.board_path))
        else:
            super().open_folder()

    def render_board(self):
        c = self.screen
        w,h = c.winfo_width(),c.winfo_height()
        if w < 5 or h < 5:
            return
        c.delete("all")
        self.image_bounds = None
        frame = self.saved_image
        if self.preview:
            frame = self.packet[1] if self.packet else None
            if frame is not None and self.board and self.overlay.get():
                frame = frame.copy()
                draw_grid(frame,self.board)
        self.source_name.config(text="实时画面    FF-Camera" if self.preview else "上次标定照片" if frame is not None else "棋盘格摆放示意")
        if frame is None:
            if self.preview:
                c.create_text(w/2,h/2,text="正在连接 FF-Camera…",font=self.font(16),fill=DIM)
                return
            unit = min(w/(COLS+3),h/(ROWS+3))
            for j in range(ROWS+1):
                for i in range(COLS+1):
                    x,y = w/2+(i-(COLS+1)/2)*unit,h/2+(j-(ROWS+1)/2)*unit
                    c.create_rectangle(x,y,x+unit,y+unit,fill=INK if (i+j)%2 else WHITE,width=0)
            return
        factor = min(w/SIZE[0],h/SIZE[1])
        tw,th = round(factor*SIZE[0]),round(factor*SIZE[1])
        ox,oy = (w-tw)//2,(h-th)//2
        self.image_bounds = (ox,oy,tw,th)
        small = cv.resize(frame,(tw,th),interpolation=cv.INTER_AREA)
        self.board_image = ImageTk.PhotoImage(Image.fromarray(cv.cvtColor(small,cv.COLOR_BGR2RGB)))
        c.create_image(ox,oy,image=self.board_image,anchor="nw")

    def streaming(self):
        # 后台释放相机后，才允许切换到九宫格拍照页。
        with closing(camera_frames()) as frames:
            while not self.stop_preview.is_set():
                frame = next(frames)
                self.packet = monotonic(),frame

    def toggle_preview(self):
        if self.calculation or self.work:
            return
        if self.preview:
            self.stop_preview.set()
            self.live_btn.config(state="disabled",text="正在关闭…")
            return
        self.packet = None
        self.stop_preview.clear()
        self.preview = self.pool.submit(self.streaming)
        self.nav()
        self.poll_preview()

    def poll_preview(self):
        if not self.preview.done():
            self.render_board()
            self.root.after(70,self.poll_preview)
            return
        error = self.preview.exception()
        self.preview = self.packet = None
        page, self.wait_page = self.wait_page, None
        self.render_board()
        self.nav()
        if error:
            self.board_message.config(text=str(error),fg=RED)
        if page is not None:
            self.switch(page)

    def calibrate_board(self):
        if self.work or self.calculation or (self.stop_preview.is_set() and self.preview):
            return
        frame = None
        if self.preview:
            if self.packet is None or monotonic()-self.packet[0] > 1.0:
                self.board_message.config(text="尚未收到新画面，未标定。",fg=RED)
                return
            frame = self.packet[1].copy()
            self.stop_preview.set()
        self.calculation = self.pool.submit(measure,frame)
        self.board_message.config(text="正在检测棋盘格内角点…",fg=BLUE)
        self.nav()
        self.root.after(50,self.finish_board)

    def finish_board(self):
        if self.preview or not self.calculation.done():
            self.root.after(50,self.finish_board)
            return
        task,self.calculation = self.calculation,None
        try:
            frame,plane = task.result()
            source = save_result(self.directory,frame,plane)
            self.reload()
            if self.session and self.session.source == source:
                self.board_message.config(text="已保存新标定。移走棋盘格，保持相机和桌面固定，进入机械臂对点。",fg=GREEN)
        except Exception as exc:
            self.board_message.config(text=f"本次未标定。{exc}",fg=RED)
        self.nav()

    def close(self):
        self.stop_preview.set()
        super().close()

    def report(self):
        render(self)


if __name__ == "__main__":
    ctypes.windll.user32.SetProcessDPIAware()
    cv.setNumThreads(2)
    window = tk.Tk()
    IntegratedApp(window, HOME / "标定结果")
    window.mainloop()
