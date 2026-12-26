"""智能抓球的 Qt Quick 入口。沿用原有 Console 的设备、任务、预检和关闭流程。"""
if __name__ == "__main__":
    import multiprocessing
    multiprocessing.freeze_support()

import ctypes
import os
from copy import deepcopy
from concurrent.futures import ThreadPoolExecutor
from decimal import Decimal
from functools import cache
from pathlib import Path
from queue import SimpleQueue
import re
import sys
from threading import Event, Lock
from time import monotonic

from PySide6.QtCore import QObject, QEvent, QTimer, Qt, Signal, Slot, Property, QUrl, QRectF, QPointF
from PySide6.QtGui import QColor, QFont, QFontDatabase, QIcon, QImage, QPainter, QPen, QPainterPath, QPolygonF
from PySide6.QtQml import QQmlApplicationEngine, qmlRegisterType
from PySide6.QtQuick import QQuickPaintedItem, QQuickWindow, QSGRendererInterface
from PySide6.QtWidgets import QApplication, QMessageBox
import PySide6.QtSvg

import pick_app as original
import pick_settings as ps
from ball_vision import check_camera_height
from grip_motion import MIN_CLOSE_LEAD, MAX_CLOSE_LEAD, STEP_DEG
from pick_offsets import Corrections

QML = Path(__file__).resolve().parent / "qml"
ICON = QML / "picker.ico"


class Dialogs:
    """保留原控制器的提示与询问，保存初始位始终默认选否。"""
    @staticmethod
    def askyesno(title, text, *, default, parent):
        return QMessageBox.question(None, title, text, QMessageBox.Yes | QMessageBox.No,
                                    QMessageBox.No) == QMessageBox.Yes

    @staticmethod
    def showerror(title, text, *, parent):
        QMessageBox.critical(None, title, text)

    @staticmethod
    def showwarning(title, text, *, parent):
        QMessageBox.warning(None, title, text)


class CameraFeed(QQuickPaintedItem):
    """以原始尺寸接收图像，缩放到可见区域并按原九宫格坐标绘制。"""
    def __init__(self, parent=None):
        super().__init__(parent)
        self.image = QImage()
        self.vision = None

    def present(self, scene, vision):
        if scene is None:
            self.image = QImage()
        else:
            frame = scene.frame
            h,w = frame.shape[:2]
            self.image = QImage(frame.data,w,h,frame.strides[0],QImage.Format_BGR888).copy()
        self.vision = vision
        self.update()

    def paint(self, painter):
        if self.image.isNull():
            return
        w,h = self.width(),self.height()
        s = min(w/self.image.width(), h/self.image.height())
        a,b = self.image.width()*s,self.image.height()*s
        dx,dy = (w-a)/2,(h-b)/2
        clip = QPainterPath()
        clip.addRoundedRect(QRectF(0,0,w,h),18,18)
        painter.setRenderHints(QPainter.Antialiasing | QPainter.SmoothPixmapTransform)
        painter.setClipPath(clip)
        painter.drawImage(QRectF(dx,dy,a,b),self.image)
        v = self.vision
        if v is None:
            return
        def point(xy):
            return QPointF(dx+(float(xy[0])+.5)*s,dy+(float(xy[1])+.5)*s)
        for line in v.inner_px:
            poly = QPolygonF([point(xy) for xy in line])
            for color,width in (("#5c7848",2),("#c0eaa5",1)):
                painter.setPen(QPen(QColor(color),width))
                painter.drawPolyline(poly)
        outline = QPolygonF([point(xy) for xy in v.outer_px])
        for color,width in (("#1c3600",4),("#a5ff67",2)):
            painter.setPen(QPen(QColor(color),width))
            painter.drawPolygon(outline)
        f = QFont("Inter")
        f.setPixelSize(12)
        f.setWeight(QFont.DemiBold)
        painter.setFont(f)
        for i in range(9):
            r,c = divmod(i,3)
            start,end = v.grid_px[r,c],v.grid_px[r+1,c+1]
            pt = point(start+.16*(end-start))
            painter.setBrush(QColor("#12503f"))
            painter.setPen(QPen(QColor("#acf2d4"),1))
            painter.drawEllipse(pt,9,9)
            painter.setPen(QColor("white"))
            painter.drawText(QRectF(pt.x()-10,pt.y()-10,20,20),Qt.AlignCenter,str(i+1))


class Value:
    """给原来的输入行提供与 Tk 变量相同的同步通知。"""
    def __init__(self, value):
        self.value = value
        self.changed = None

    def get(self):
        return self.value

    def set(self, value):
        self.value = value
        if self.changed:
            self.changed()


class Item:
    def __init__(self, text="", fg=original.INK, enabled=True):
        self.data = dict(text=text,fg=fg,enabled=enabled)
        self.command = None

    def configure(self, **kw):
        for key in ("text","fg"):
            if key in kw:
                self.data[key] = str(kw[key])
        if "state" in kw:
            self.data["enabled"] = kw["state"] != "disabled"
        if "command" in kw:
            self.command = kw["command"]

    config = configure


class Row(ps._Row):
    def __init__(self, panel, field):
        self.panel,self.field = panel,field
        self.syncing,self.error = False,""
        self.entry,self.scale = Item(),Item()
        self.text,self.value = Value(f"{field.default:g}"),Value(field.default)
        self.text.changed,self.value.changed = self._typed,self._slid

    def view(self):
        f = self.field
        return dict(key=f.name,title=f.title,unit=f.unit,low=f.low,high=f.high,
                    step=f.step,span=f.span,text=self.text.get(),value=self.value.get(),
                    enabled=self.entry.data["enabled"],error=self.error)


class Settings(ps._Settings):
    """仅接替控件创建和显隐，解析、同步、锁定和保存由 pick_settings 实现。"""
    def __init__(self, ui):
        self.ui,self.enabled,self.saved = ui,True,None
        self.accel = Value(False)
        self.status,self.save_btn,self.toggle = Item(fg=original.MUTED),Item(),Item()
        self.rows = {field.name:Row(self,field) for field in ps.FIELDS}
        self.load(initial=True)

    def display(self):
        self.group = ps.ACCELS + (ps.SPEEDS[-1],) if self.accel.get() else ps.SPEEDS
        self._refresh()

    def view(self):
        return dict(accel=self.accel.get(),toggle=self.toggle.data,save=self.save_btn.data,
                    status=self.status.data,rows=[self.rows[f.name].view() for f in self.group])


class Console(original.Console):
    """Qt 只接替窗口、控件和图像显示，不重写任何设备动作。"""
    def __init__(self, root, directory):
        self.root,self.directory,self.model = root,directory,original.MODEL
        self.pool = ThreadPoolExecutor(max_workers=1,thread_name_prefix="机械臂")
        self.io_pool = ThreadPoolExecutor(max_workers=2,thread_name_prefix="待机")
        self.connection = original.ArmConnection()
        self.events = SimpleQueue()
        self.scene_lock = Lock()
        self.data = self.scene = self.shown = self.job = self.stream = None
        self.stopping = self.closing = self.open_cal = self.recording = self.failed = False
        self.cancel,self.halt,self.prep_cancel = Event(),Event(),Event()
        self.fixed_positions = self.active_log = self.preparing = self.attempted = None
        self.offsets,self.routes = original.DEFAULTS,{}
        self.link_note = self.route_note = self.log_issue = self.warning = ""
        self.last_ui = monotonic()
        self.ready = Value(False)
        self.labels = {}
        for name in ("meta","cam","state","xyz","rpy","route","tip","prep_note",
                     "edit_offsets","record","go_home","precheck_btn","auto_btn","calibrate","reload",
                     "arm_check","cancel_btn","logs_btn"):
            self.labels[name] = Item()
            setattr(self,name,self.labels[name])
        self.logs_btn.config(text="运行日志",fg=original.BLUE)
        self.meta.config(text="正在读取联合标定…",fg=original.MUTED)
        self.state.config(text="正在载入参数")
        self.cam.config(text="等待相机",fg=original.MUTED)
        self.precheck_btn.config(state="disabled")
        self.prep_note.config(text="正在读取标定和参数",fg=original.MUTED)
        self.rows = {k:(Item("—"),Item("等待识别"),Item()) for k in original.BALLS}
        self.locations = {k:Item("—") for k in original.BALLS}
        self.settings = Settings(self)
        self.controls()

    def draw(self):
        self.root.camera.present(self.shown,self.data[1] if self.shown is not None else None)

    def loaded(self, data):
        super().loaded(data)
        self.rpy.config(text="姿态 %.2f° / %.2f° / %.2f°" % tuple(data[0]["actual_position"][3:]))

    def card_offset(self, key, ball):
        # 只读当前生效的补偿值，编辑框里的草稿不参与显示。
        if self.offsets is None:
            return None
        offset = self.offsets[key]
        cell = ball.cell if ball and ball.inside else None
        return dict(right=list(offset.right_mm), down=offset.down_mm, cell=cell)

    def view(self):
        result = {key:it.data for key,it in self.labels.items()}
        # 主画面仅展示任务进程。单球的名称和格号取自本次任务锁定的目标。
        # 运动前检查不创建抓取日志，仍要在画面下方显示当前步骤。
        route = self.route_note if self.checking else ""
        if self.route_note and self.active_log is not None:
            _, name, cell = self.active_log.info[:3]
            route = (f"{name}   ·   第 {cell} 格    下降抓取  →  抬起  →  回位放球"
                     if name else self.route_note)
            deadline = getattr(self,"auto_deadline",None)
            if deadline is not None:
                remaining = max(0.,deadline-original.monotonic())
                route = f"剩余 {remaining:.0f} 秒    ·    {route}"
        result["route"] = dict(result["route"], text=route)
        if self.offsets is None:
            result["meta"] = dict(result["meta"], text="更多设置读取失败")
        done,total,label = self.check_progress
        result["precheck"] = dict(active=self.checking,done=done,total=total,label=label)
        result["ready"] = self.ready.get()
        result["cameraOn"] = self.shown is not None
        result["closing"] = self.closing
        fresh = self.shown is not None and 0 <= original.monotonic()-self.shown.at <= original.FRESH
        balls = self.shown.balls if fresh else {}
        result["balls"] = [dict(key=key,name=name,diameter=original.DIAMETER[key],
                            location=self.locations[key].data,offset=self.card_offset(key,balls.get(key)),
                            status=self.rows[key][1].data,enabled=self.rows[key][2].data["enabled"])
                            for key,name in original.BALLS.items()]
        return result


class Dashboard(QObject):
    changed = Signal()
    settingsChanged = Signal()
    editorChanged = Signal()

    def __init__(self, directory=original.HOME/"标定结果"):
        super().__init__()
        self.window = self.camera = None
        self.console = Console(self,directory)
        self.draft = None
        self._display = self._settings = self._editor = {}
        self.publish()

    @Property("QVariantMap",notify=changed)
    def display(self):
        return self._display

    @Property("QVariantMap",notify=settingsChanged)
    def tuning(self):
        return self._settings

    @Property("QVariantMap",notify=editorChanged)
    def editor(self):
        return self._editor

    def publish(self):
        display = self.console.view()
        if display != self._display:
            self._display = deepcopy(display)
            self.changed.emit()
        settings = self.console.settings.view()
        if settings != self._settings:
            self._settings = deepcopy(settings)
            self.settingsChanged.emit()

    def start(self):
        self.console.restart()
        self.console.tick()

    def after(self, ms, callback):
        # 只排下一帧，确认对话框阻塞期间不允许控制器重入。
        self.publish()
        QTimer.singleShot(ms,callback)

    def destroy(self):
        QApplication.quit()

    def eventFilter(self, obj, event):
        if (event.type()==QEvent.KeyPress and event.key()==Qt.Key_Escape
                and QApplication.activeModalWidget() is None):
            if not event.isAutoRepeat():
                if self.draft is not None:
                    self.cancelEditor()
                else:
                    self.action("cancel_btn")
            return True
        return False

    @Slot()
    def requestClose(self):
        if not self.console.closing:
            self.console.close()
            self.publish()

    @Slot(str)
    def action(self, name):
        c = self.console
        if c.closing or self.draft is not None:
            return
        if name in c.rows:
            if c.rows[name][2].data["enabled"]:
                c.begin(name)
        elif name == "save":
            if c.settings.save_btn.data["enabled"]:
                c.settings.save_btn.command()
        elif c.labels[name].data["enabled"]:
            if name=="arm_check":
                c.ready.set(not c.ready.get())
                c.controls()
            elif name=="edit_offsets":
                self.open_editor()
            elif name=="precheck_btn":
                # 控制器核实现场授权后执行检查和张手。机械臂出发另由自动抓取触发。
                c.check_before_motion()
            else:
                actions = {"reload":c.restart,"logs_btn":c.open_logs,"record":c.record_home,
                           "calibrate":c.calibration,"go_home":lambda:c.begin(None),
                           "auto_btn":lambda:c.begin("auto"),"cancel_btn":c.stop}
                actions[name]()
        self.publish()

    @Slot(bool)
    def switchGroup(self, accel):
        s = self.console.settings
        if s.toggle.data["enabled"] and self.draft is None:
            s.accel.set(accel)
            s.display()
            self.publish()

    @Slot(str,str)
    def edit(self, key, text):
        row = self.console.settings.rows[key]
        if row.entry.data["enabled"] and self.draft is None:
            row.text.set(text)
            self.console.controls()
            self.publish()

    @Slot(str)
    def formatValue(self, key):
        self.console.settings.rows[key]._format(None)
        self.publish()

    @Slot(str,float)
    def slide(self, key, number):
        row = self.console.settings.rows[key]
        if row.scale.data["enabled"] and self.draft is None:
            row.field.check(number)
            row.value.set(number)
            self.console.controls()
            self.publish()

    @staticmethod
    def numbers(item):
        return [f"{n:g}" for n in (*item.right_mm,item.down_mm,item.close_max_lead)]

    @staticmethod
    def optional_text(value):
        # 不因打开后直接保存而截短原有数值，也不向输入框填入科学记数法。
        return "" if value is None else format(Decimal(str(value)), "f").removesuffix(".0")

    @staticmethod
    def optional_value(text, label):
        text = text.strip()
        if not text:
            return None
        if not re.fullmatch(r"[+-]?(?:[0-9]+(?:\.[0-9]*)?|\.[0-9]+)", text):
            raise ValueError(f"{label}请填数字或留空。")
        return float(text)

    def open_editor(self):
        c = self.console
        if c.job or c.stopping or c.closing or not c.data:
            return
        c.ready.set(False)
        c.controls()
        self.draft = {key:self.numbers(item) for key,item in c.offsets.items()}
        settings = c.offsets if isinstance(c.offsets, Corrections) else Corrections(c.offsets)
        self.camera_text = f"{settings.camera_height_mm:.1f}".removesuffix(".0")
        self.yaw_text = self.optional_text(settings.finger_yaw_deg)
        self.floor_text = self.optional_text(settings.tip_floor_mm)
        self.selected = "baseball"
        self.preview()

    @Slot(str)
    def choose(self, key):
        self.selected = key
        self.preview()

    @Slot(int,str)
    def offset(self, index, value):
        self.draft[self.selected][index] = value
        self.preview()

    @Slot(str)
    def cameraHeight(self, value):
        self.camera_text = value
        self.preview()

    @Slot(str)
    def fingerYaw(self, value):
        self.yaw_text = value
        self.preview()

    @Slot(str)
    def tipFloor(self, value):
        self.floor_text = value
        self.preview()

    @Slot(str)
    def closeMaxLead(self, value):
        self.draft[self.selected][10] = value
        self.preview()

    @Slot()
    def resetOffsets(self):
        self.draft[self.selected] = self.numbers(original.DEFAULTS[self.selected])
        self.preview()

    def preview(self):
        items,error = {},""
        try:
            if not re.fullmatch(r"[0-9]+(?:\.[0-9]?)?", self.camera_text.strip()):
                raise ValueError("摄像头高度需填毫米数，最多一位小数。")
            height = check_camera_height(float(self.camera_text))
        except ValueError as exc:
            error = str(exc)
        for key,fields in self.draft.items():
            if not re.fullmatch(r"[0-9]+(?:\.[0-9]?)?", fields[10].strip()):
                error = error or f"{original.BALLS[key]}的手指跟随偏差请填角度，最多一位小数。"
                continue
            try:
                values = [float(text) for text in fields]
            except ValueError:
                error = error or f"{original.BALLS[key]}的九格和高度都需要填写数字。"
                continue
            try:
                item = original.Offset(tuple(values[:9]),values[9],values[10])
                if self.console.data[2][key].z_mm-item.down_mm <= 0:
                    raise ValueError("抓取 Z 必须大于零。")
                items[key] = item
            except ValueError as exc:
                error = error or f"{original.BALLS[key]}  {exc}"
        settings = None
        if not error:
            try:
                settings = Corrections(items, height,
                                       self.optional_value(self.yaw_text, "单指安装角"),
                                       self.optional_value(self.floor_text, "指尖基准 Z"))
            except ValueError as exc:
                error = str(exc)
        key = self.selected
        z = f"{original.pick_z(self.console.data[2],key,items):.3f} mm" if key in items else "—"
        self._editor = dict(active=True,key=key,fields=self.draft[key][:10],z=z,error=error,
                            cameraHeight=self.camera_text,
                            fingerYaw=self.yaw_text, tipFloor=self.floor_text,
                            estimated=(original.DEFAULTS.finger_yaw_deg is not None
                                       or original.DEFAULTS.tip_floor_mm is not None),
                            closeMaxLead=self.draft[key][10],
                            leadRange=f"{MIN_CLOSE_LEAD:g}° – {MAX_CLOSE_LEAD:g}°，步长 {STEP_DEG:g}°",
                            limits=f"水平 ±{original.MAX_RIGHT} mm，高度下调 ±{original.MAX_DOWN} mm")
        self.editorChanged.emit()
        return settings

    @Slot()
    def commit(self):
        values = self.preview()
        if values is None:
            return
        try:
            self.console.apply_offsets(values)
        except (OSError,ValueError) as exc:
            Dialogs.showerror("设置未保存",str(exc),parent=self)
            return
        self.console.state.config(text="设置已保存并应用。")
        self.cancelEditor()
        self.publish()

    @Slot()
    def cancelEditor(self):
        self.draft = None
        self._editor = {}
        self.editorChanged.emit()


@cache
def _class_icon(size):
    # 窗口类在整个进程内共享图标，不能借用会随某个窗口销毁的 Qt 图标句柄。
    load = ctypes.WinDLL("user32", use_last_error=True).LoadImageW
    load.argtypes = [ctypes.c_void_p, ctypes.c_wchar_p, ctypes.c_uint,
                     ctypes.c_int, ctypes.c_int, ctypes.c_uint]
    load.restype = ctypes.c_void_p
    image_icon, from_file = 1, 0x10
    handle = load(None, str(ICON), image_icon, size, size, from_file)
    if not handle:
        raise ctypes.WinError(ctypes.get_last_error())
    return handle


def _set_window_icons(window, icon):
    window.setIcon(icon)
    # Windows 任务栏也可能取窗口类的图标。只设置当前进程自己的 Qt 窗口类。
    hwnd = ctypes.c_void_p(window.winId())
    user = ctypes.WinDLL("user32", use_last_error=True)
    set_class = user.SetClassLongPtrW
    set_class.argtypes = [ctypes.c_void_p, ctypes.c_int, ctypes.c_void_p]
    set_class.restype = ctypes.c_void_p
    dpi = user.GetDpiForWindow(hwnd)
    if not dpi:
        raise RuntimeError("主窗口尚未创建")
    # GCLP_HICON、GCLP_HICONSM 对应系统定义的大、小图标宽度。
    for index, metric in ((-14, 11), (-34, 49)):
        handle = _class_icon(user.GetSystemMetricsForDpi(metric, dpi))
        ctypes.set_last_error(0)
        if not set_class(hwnd, index, handle) and ctypes.get_last_error():
            raise ctypes.WinError(ctypes.get_last_error())


def application():
    # 相机的 paint 由 Python 实现，与事件循环同线程执行，避免互等解释器锁。
    # 界面合成和折射仍由 Direct3D 11 在显卡上执行。
    os.environ["QSG_RENDER_LOOP"] = "basic"
    ctypes.OleDLL("shell32").SetCurrentProcessExplicitAppUserModelID("JakaVisionGrasping.BallPicker")
    QQuickWindow.setGraphicsApi(QSGRendererInterface.Direct3D11)
    app = QApplication(sys.argv)
    app.setQuitOnLastWindowClosed(False)
    app.setApplicationName("智能抓球")
    icon = QIcon(str(ICON))
    if not icon.availableSizes():
        raise RuntimeError(f"抓球图标加载失败：{ICON}")
    app.setWindowIcon(icon)
    for file in ("Inter.ttf","NotoSansSC.ttf"):
        if QFontDatabase.addApplicationFont(str(QML/"fonts"/file)) < 0:
            raise RuntimeError(f"字体加载失败：{file}")
    font = QFont()
    font.setFamilies(["Inter","Noto Sans SC"])
    font.setPixelSize(15)
    app.setFont(font)
    original.messagebox = ps.messagebox = Dialogs
    qmlRegisterType(CameraFeed,"Picker",1,0,"CameraFeed")
    return app


def load_window(app, board):
    engine = QQmlApplicationEngine()
    engine.rootContext().setContextProperty("board",board)
    engine.load(QUrl.fromLocalFile(str(QML/"Main.qml")))
    if not engine.rootObjects():
        raise RuntimeError("QML 主窗口加载失败")
    board.window = engine.rootObjects()[0]
    board.camera = board.window.findChild(CameraFeed,"camera")
    if board.camera is None:
        raise RuntimeError("相机视图未初始化")
    board.window.installEventFilter(board)
    _set_window_icons(board.window, app.windowIcon())
    board.window.show()
    return engine


def main():
    original.cv.setNumThreads(2)
    app = application()
    kernel = ctypes.WinDLL("kernel32",use_last_error=True)
    kernel.CreateMutexW.argtypes = [ctypes.c_void_p,ctypes.c_int,ctypes.c_wchar_p]
    kernel.CreateMutexW.restype = ctypes.c_void_p
    lock = kernel.CreateMutexW(None,False,"Local\\JakaVisionGrasping")
    if not lock or ctypes.get_last_error()==183:
        Dialogs.showerror("智能抓球","已有抓球窗口或无法独占控制，请检查。",parent=None)
        return 1
    board = Dashboard()
    engine = load_window(app,board)
    board.start()
    result = app.exec()
    engine.deleteLater()
    return result


if __name__=="__main__":
    sys.exit(main())
