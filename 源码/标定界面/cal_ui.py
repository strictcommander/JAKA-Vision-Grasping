"""标定界面的 Qt 视图。保留原有控制器的按钮状态、定时回调和画布坐标。"""
import ctypes
from functools import cache
import os
from pathlib import Path
import sys
from types import SimpleNamespace

from PySide6.QtCore import QObject, Property, Signal, Slot, QTimer, Qt, QUrl, QPointF, QRectF
from PySide6.QtGui import QColor, QFont, QFontDatabase, QIcon, QPainter, QPainterPath, QPen
from PySide6.QtQml import QQmlApplicationEngine, qmlRegisterType
from PySide6.QtQuick import QQuickPaintedItem, QQuickWindow, QSGRendererInterface
from PySide6.QtWidgets import QApplication, QMessageBox
import PySide6.QtSvg
from PIL.ImageQt import ImageQt

FROZEN = getattr(sys, "frozen", False)
BASE = Path(sys._MEIPASS) if FROZEN else Path(__file__).resolve().parents[1]
UI = BASE / "标定界面"
GLASS = BASE / "抓球源码" / "qml"
HOME = Path(sys.executable).parent if FROZEN else BASE.parent
if not FROZEN:
    sys.path[:0] = [str(BASE / name) for name in ("台面标定源码", "联合标定源码", "一体标定源码")]


class Dialogs:
    @staticmethod
    def askyesno(title, text, **options):
        fn = QMessageBox.warning if options.get("icon") == "warning" else QMessageBox.question
        return fn(None, title, text, QMessageBox.Yes | QMessageBox.No, QMessageBox.No) == QMessageBox.Yes

    @staticmethod
    def showerror(title, text, **options):
        QMessageBox.critical(None, title, text)


class Field:
    def __init__(self, text="", fg="#526780", enabled=True, visible=True):
        self.data = dict(text=text, fg=fg, enabled=enabled, visible=visible)
        self.value = False

    def config(self, **changes):
        for key in ("fg", "text"):
            if key in changes:
                self.data[key] = changes[key]
        if "state" in changes:
            self.data["enabled"] = changes["state"] == "normal"

    def __getitem__(self, key):
        if key == "state":
            return "normal" if self.data["enabled"] else "disabled"
        return self.data[key]

    def get(self):
        return self.value

    def set(self, value):
        self.value = value

    def pack(self, **options):
        self.data["visible"] = True

    def pack_forget(self):
        self.data["visible"] = False

    def winfo_manager(self):
        return self.data["visible"]


class Surface(QQuickPaintedItem):
    """按控制器传入的像素位置绘图，选点、放大镜和标定继续共用原坐标变换。"""
    def __init__(self, parent=None):
        super().__init__(parent)
        self.canvas = None

    def paint(self, painter):
        if self.canvas is None:
            return
        painter.setRenderHint(QPainter.Antialiasing)
        clip = QPainterPath()
        clip.addRoundedRect(self.boundingRect(), 17, 17)
        painter.setClipPath(clip)
        for kind, xy, opt in self.canvas.items.values():
            if kind == "image":
                img = opt["image"]
                if not img:
                    continue
                x, y = xy
                if opt.get("anchor") != "nw":
                    x -= img.width() // 2
                    y -= img.height() // 2
                painter.drawImage(QPointF(x, y), img)
                continue
            if kind == "text":
                size, bold = opt["font"]
                font = QFont(QApplication.font())
                font.setPixelSize(size)
                font.setWeight(QFont.DemiBold if bold else QFont.Normal)
                painter.setFont(font)
                painter.setPen(QColor(opt["fill"]))
                x, y = xy
                painter.drawText(QRectF(x-160, y-20, 320, 40), Qt.AlignCenter, opt["text"])
                continue
            x, y, x2, y2 = xy
            if kind == "line":
                pen = QPen(QColor(opt["fill"]), opt["width"])
                if "dash" in opt:
                    pen.setDashPattern([2.5, 2])
                painter.setPen(pen)
                painter.drawLine(QPointF(x, y), QPointF(x2, y2))
                continue
            rect = QRectF(x, y, x2-x, y2-y)
            painter.setPen(QPen(QColor(opt["outline"]), opt["width"]) if "outline" in opt else Qt.NoPen)
            painter.setBrush(QColor(opt["fill"]) if "fill" in opt else Qt.NoBrush)
            if kind == "oval":
                painter.drawEllipse(rect)
            elif opt.get("tags") == "pins":
                painter.drawRoundedRect(rect, 10, 10)
            else:
                painter.drawRect(rect)


class Canvas:
    def __init__(self, redraw):
        self.surface = None
        self.redraw = redraw
        self.items = {}
        self.serial = 0
        self.cursor = ""

    def config(self, cursor):
        self.cursor = cursor

    def winfo_width(self):
        return int(self.surface.width()) if self.surface else 0

    def winfo_height(self):
        return int(self.surface.height()) if self.surface else 0

    def update(self):
        if self.surface:
            self.surface.update()

    def delete(self, tag):
        if tag == "all":
            self.items.clear()
        else:
            self.items = {i: item for i, item in self.items.items() if item[2].get("tags") != tag}
        self.update()

    def add(self, kind, xy, opt):
        self.serial += 1
        self.items[self.serial] = [kind, xy, opt]
        self.update()
        return self.serial

    def create_image(self, *xy, **opt):
        return self.add("image", xy, opt)

    def create_rectangle(self, *xy, **opt):
        return self.add("rect", xy, opt)

    def create_oval(self, *xy, **opt):
        return self.add("oval", xy, opt)

    def create_text(self, *xy, **opt):
        return self.add("text", xy, opt)

    def create_line(self, *xy, width=1, **opt):
        return self.add("line", xy, dict(opt, width=width))

    def coords(self, index, x, y):
        self.items[index][1] = (x, y)
        self.update()

    def itemconfigure(self, index, **opt):
        if isinstance(index, Field):
            index.config(**opt)
            return
        self.items[index][2].update(opt)
        self.update()


class Desk(QObject):
    changed = Signal()

    def __init__(self):
        super().__init__()
        self.window = None
        self.closed = False
        self.controls = {}
        self.actions = {}
        self.canvases = {}
        self.pending = set()
        self._ui = {}

    def field(self, key, *args, **kwargs):
        self.controls[key] = field = Field(*args, **kwargs)
        return field

    @Property("QVariantMap", notify=changed)
    def ui(self):
        return self._ui

    def publish(self):
        if self.closed:
            return
        ui = {name: field.data.copy() for name, field in self.controls.items()}
        ui.update(self.controller.view_state())
        if self._ui != ui:
            self._ui = ui
            self.changed.emit()

    def after(self, ms, callback, *args):
        timer = QTimer(self)
        self.pending.add(timer)
        timer.setSingleShot(True)
        def run():
            self.pending.remove(timer)
            timer.deleteLater()
            if not self.closed:
                callback(*args)
                self.publish()
        timer.timeout.connect(run)
        timer.start(ms)
        return timer

    def after_cancel(self, timer):
        if timer in self.pending:
            timer.stop()
            self.pending.remove(timer)
            timer.deleteLater()

    def withdraw(self):
        self.window.hide()

    def destroy(self):
        self.closed = True
        self.window.hide()
        QApplication.quit()

    @Slot()
    def close(self):
        if not self.closed:
            self.controller.close()

    @Slot(str)
    def action(self, name):
        if not self.closed and self.controls[name].data["enabled"] and self.controls[name].data["visible"]:
            self.actions[name]()
            self.publish()

    @Slot(str)
    def resizeView(self, name):
        canvas = self.canvases[name]
        if not self.closed and canvas.surface:
            canvas.redraw()
            self.publish()

    @Slot(str, str, float, float)
    def pointer(self, name, kind, x, y):
        self.controller.pointer(name, kind, SimpleNamespace(x=x, y=y))
        self.publish()

    @Slot(int)
    def highlight(self, index):
        self.controller.highlight(index if index >= 0 else None)


def use_qt(*modules):
    # 只在新界面进程内替换窗口提示和图像显示，原 Tk 入口保持独立。
    for module in modules:
        if hasattr(module, "messagebox"):
            module.messagebox = Dialogs
        if hasattr(module, "ImageTk"):
            module.ImageTk = SimpleNamespace(PhotoImage=ImageQt)


@cache
def native_icon(path, size):
    load = ctypes.WinDLL("user32", use_last_error=True).LoadImageW
    load.argtypes = [ctypes.c_void_p, ctypes.c_wchar_p, ctypes.c_uint, ctypes.c_int, ctypes.c_int, ctypes.c_uint]
    load.restype = ctypes.c_void_p
    handle = load(None, str(path), 1, size, size, 0x10)
    if not handle:
        raise ctypes.WinError(ctypes.get_last_error())
    return handle


def window_icon(win, path):
    win.setIcon(QApplication.windowIcon())
    hwnd = ctypes.c_void_p(win.winId())
    user = ctypes.WinDLL("user32", use_last_error=True)
    change = user.SetClassLongPtrW
    change.argtypes = [ctypes.c_void_p, ctypes.c_int, ctypes.c_void_p]
    change.restype = ctypes.c_void_p
    dpi = user.GetDpiForWindow(hwnd)
    if not dpi:
        raise RuntimeError("标定窗口创建失败")
    for index, metric in ((-14, 11), (-34, 49)):
        handle = native_icon(path, user.GetSystemMetricsForDpi(metric, dpi))
        ctypes.set_last_error(0)
        if not change(hwnd, index, handle) and ctypes.get_last_error():
            raise ctypes.WinError(ctypes.get_last_error())


def application(name, key):
    os.environ["QSG_RENDER_LOOP"] = "basic"
    ctypes.OleDLL("shell32").SetCurrentProcessExplicitAppUserModelID("JakaVision.Calibration." + key)
    QQuickWindow.setGraphicsApi(QSGRendererInterface.Direct3D11)
    app = QApplication(sys.argv)
    app.setApplicationName(name)
    app.setQuitOnLastWindowClosed(False)
    app.icon_path = UI / (key + ".ico")
    icon = QIcon(str(app.icon_path))
    if not icon.availableSizes():
        raise RuntimeError("无法载入标定图标")
    app.setWindowIcon(icon)
    for font in ("Inter.ttf", "NotoSansSC.ttf"):
        if QFontDatabase.addApplicationFont(str(GLASS / "fonts" / font)) < 0:
            raise RuntimeError("无法加载 " + font)
    font = QFont()
    font.setFamilies(["Inter", "Noto Sans SC"])
    font.setPixelSize(15)
    app.setFont(font)
    qmlRegisterType(Surface, "Calibration", 1, 0, "Surface")
    return app


def open_window(app, desk, filename):
    desk.publish()
    engine = QQmlApplicationEngine()
    engine.rootContext().setContextProperty("desk", desk)
    engine.load(QUrl.fromLocalFile(str(UI / filename)))
    if not engine.rootObjects():
        raise RuntimeError("标定界面加载失败")
    desk.window = win = engine.rootObjects()[0]
    window_icon(win, app.icon_path)
    for name, canvas in desk.canvases.items():
        view = win.findChild(Surface, name)
        if view is None:
            raise RuntimeError("缺少画面 " + name)
        view.canvas = canvas
        canvas.surface = view
        canvas.redraw()
    desk.publish()
    win.show()
    return engine
