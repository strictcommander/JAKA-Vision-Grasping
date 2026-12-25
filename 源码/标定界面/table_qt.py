"""台面标定的 Qt 入口。沿用原始取流、标定、记录和加载过程。"""
if __name__ == "__main__":
    import multiprocessing
    multiprocessing.freeze_support()

from concurrent.futures import ThreadPoolExecutor
from threading import Event
import sys
import cal_ui as ui
import app as table
import grip_panel as grip
from hand import PAUSE, RUN, STOP
from heights import BALLS


class Grip(grip.GripPanel):
    def __init__(self, app):
        self.app = app
        self.process = self.ball = self.result = None
        self.homing = self.homed = False
        self.grips = {}
        root = app.root
        self.choices = {}
        for key, title in BALLS.items():
            self.choices[key] = root.field(key, title, enabled=False)
            root.actions[key] = lambda k=key: self.select(k)
        for key, title, fn in (
            ("check", "检测连接", lambda: self.begin(inspect=True)),
            ("home", "三指归零", lambda: self.begin(homing=True)),
            ("start", "开始加载", self.begin), ("pause", "暂停加载", lambda: self.switch(PAUSE)),
            ("resume", "继续加载", lambda: self.switch(RUN)), ("end", "停止加载", lambda: self.switch(STOP)),
        ):
            setattr(self, key, root.field(key, title, enabled=False))
            root.actions[key] = fn
        self.buttons = (*self.choices.values(), self.check, self.home, self.start, self.pause, self.resume, self.end)
        self.note = root.field("gripNote")


class Table(table.App):
    def __init__(self, root, results):
        ui.use_qt(table, grip)
        self.root, self.results = root, results
        root.controller = self
        self.pool = ThreadPoolExecutor(max_workers=2)
        self.stop = Event()
        self.packet = self.raw = self.plane = self.job = self.height_job = None
        self.frame_id = 0
        self.viewport = None
        self.scale = 1
        self.closing = False
        self.saved = max(table.boards(results), default=None)
        self.enabled = ui.Field()
        self.go = root.field("go", "一键标定", enabled=False)
        self.reuse = root.field("reuse", "使用上次标定", enabled=False, visible=bool(self.saved))
        self.files = root.field("files", "标定记录", visible=results.is_dir())
        self.height_folder = root.field("heightFolder", "高度记录")
        self.height_note = root.field("heightNote")
        self.status = root.field("status", "未标定")
        self.count = root.field("count", "—")
        self.rms = root.field("rms", "—")
        self.peak = root.field("peak", "—")
        text = ("相机、台面未动可沿用上次标定。重标成功会覆盖旧标定，需要重新对点。"
                if self.saved else "请将棋盘格横放在台面上，让全部内角点清晰可见。")
        self.hint = root.field("hint", text)
        self.toggle = root.field("toggle", "显示标定点", enabled=False)
        self.fps = root.field("fps", "正在连接 FF-Camera")
        self.dot = root.field("dot")
        self.coords = root.field("coords", "标定后移动鼠标查看")
        self.view = root.canvases["live"] = ui.Canvas(self.resize_image)
        self.item = self.view.create_image(0, 0, anchor="nw", image="")
        self.note = ui.Field("正在加载模型和相机…")
        self.grip = Grip(self)
        self.height_buttons, self.height_values = {}, {}
        for key, name in BALLS.items():
            self.height_buttons[key] = root.field("record_"+key, "记录"+name+"高度", enabled=False)
            self.height_values[key] = root.field("height_"+key, "未记录")
            root.actions["record_"+key] = lambda k=key: self.record_height(k)
        root.actions.update(go=self.start, reuse=self.restore, files=self.open_results,
                            toggle=lambda: self.enabled.set(not self.enabled.get()),
                            heightFolder=lambda: self.open_folder(results / "抓取高度"))
        self.refresh_heights()

    def connect_camera(self, model_path):
        self.worker = self.pool.submit(self.stream, model_path)
        self.tick_id = self.root.after(20, self.tick)

    def resize_image(self):
        if self.raw is not None and self.packet is not None and not self.worker.done():
            self.present(self.packet)

    def pointer(self, name, kind, event):
        if kind == "move":
            self.motion(event)
        elif kind == "leave":
            self.coords.config(text="移动鼠标查看" if self.plane else "标定后移动鼠标查看", fg=table.DIM)

    def view_state(self):
        # 只收起静态记录。当前动作、实时反馈、确认及故障消息原样显示。
        status, note = self.height_note["text"], self.grip.note["text"]
        details = []
        if self.heights:
            reference = table.reference(next(iter(self.heights.values())))
            if status.endswith("    " + reference):
                status = status.removesuffix("    " + reference)
                details.append(reference)
        if self.grip.ball and self.grip.grips and not self.grip.busy:
            old = self.grip.grips.get(self.grip.ball)
            if old:
                previous = (f"上次设定 {old['drive_setting']}    三指角度 {grip.triple(old['angles_deg'])}°"
                            f"    电流 {grip.triple(old['currents_ma'])} mA")
                if previous in note:
                    note = note.replace(previous + "    ", "")
                    details.append(previous)
        return dict(frame=self.raw is not None, cameraMessage=self.note.data["text"],
                    heightStatus=status, gripStatus=note, details="\n".join(details),
                    selected=list(BALLS).index(self.grip.ball) if self.grip.ball else -1,
                    grid=self.enabled.get(), calibrated=self.plane is not None, busy=self.grip.busy,
                    balls=list(BALLS), confidence=f"{table.CONFIDENCE:.0%}")


def main():
    table.cv.setNumThreads(4)
    app = ui.application("台面标定", "table")
    desk = ui.Desk()
    console = Table(desk, ui.HOME / "标定结果")
    engine = ui.open_window(app, desk, "Table.qml")
    console.connect_camera((ui.BASE if ui.FROZEN else ui.HOME / "识别模型") / "balls.onnx")
    result = app.exec()
    engine.deleteLater()
    return result


if __name__ == "__main__":
    sys.exit(main())
