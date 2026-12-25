"""在离屏的真实 Qt 窗口中测试，替换所有动作入口，只用合成图像。"""
import ctypes
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import numpy as np
from PySide6.QtCore import QCoreApplication, QEvent, QPointF, Qt
from PySide6.QtGui import QImage
from PySide6.QtTest import QTest

import pick_qt as qt


class WindowTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = qt.application()

    def setUp(self):
        folder = self.enterContext(TemporaryDirectory())
        self.enterContext(patch.object(qt.original, "monotonic", return_value=30.))
        self.enterContext(patch("pick_task.monotonic", return_value=30.))
        self.enterContext(patch.object(qt.original, "ArmConnection"))
        self.board = qt.Dashboard(Path(folder))
        c = self.c = self.board.console
        for name in ("open_logs","restart","calibration","record_home","begin","stop","apply_offsets"):
            setattr(c,name,Mock())
        c.settings.save_btn.command = Mock()
        self.engine = qt.load_window(self.app,self.board)
        self.win = self.board.window
        self.win.setPosition(5000,5000)
        self.win.resize(1340,882)
        grid = np.indices((4,4))[::-1].transpose(1,2,0)*180 + (360,90)
        vision = SimpleNamespace(grid_px=grid,outer_px=grid[[0,0,3,3],[0,3,3,0]],
                                 inner_px=grid[[[0,3],[0,3],[1,1],[2,2]],[[1,1],[2,2],[0,3],[0,3]]])
        c.data = ({},vision,{k:SimpleNamespace(z_mm=80.) for k in qt.original.BALLS})
        ball = SimpleNamespace(cell=4,inside=True,stable=True,table_xy=(0.,0.))
        c.shown = SimpleNamespace(at=30.,locked=False,issues=(),balls={"tennis":ball},
                                  frame=np.zeros((720,1280,3),dtype=np.uint8))
        c.draw()
        c.controls()
        self.board.publish()
        QTest.qWait(100)

    def tearDown(self):
        self.win.hide()
        self.engine.deleteLater()
        QCoreApplication.sendPostedEvents(None,QEvent.DeferredDelete)
        self.c.pool.shutdown()
        self.c.io_pool.shutdown()

    def item(self, name, *, required=True):
        def find(obj):
            if obj.objectName()==name:
                return obj
            for item in obj.childItems():
                child = find(item)
                if child is not None:
                    return child
        result = find(self.win.contentItem())
        if required:
            self.assertIsNotNone(result,name)
        return result

    def pos(self,name,fraction=.5):
        item = self.item(name)
        return item.mapToScene(QPointF(fraction*item.width(),item.height()/2)).toPoint()

    def click(self, name):
        QTest.mouseClick(self.win,Qt.LeftButton,Qt.NoModifier,self.pos(name))
        QTest.qWait(20)

    def test_camera_placeholder_center(self):
        badge = self.item("cameraPlaceholder")
        monitor = self.item("monitor")
        self.assertFalse(badge.isVisible())
        self.c.shown = None
        self.c.cam.config(text="无实时画面")
        self.c.draw()
        self.board.publish()
        for size in ((1460,918),(1050,704)):
            with self.subTest(size=size):
                self.win.resize(*size)
                QTest.qWait(100)
                self.assertTrue(badge.isVisible())
                center = badge.mapToItem(monitor,QPointF(badge.width()/2,badge.height()/2))
                # Qt 居中时可能对齐至整像素。
                self.assertAlmostEqual(center.x(),monitor.width()/2,delta=.5)
                self.assertAlmostEqual(center.y(),monitor.height()/2,delta=.5)

    def test_window_and_class_icons(self):
        # 窗口和窗口类都要有独立的大小图标，避免只验证标题栏。
        user = ctypes.WinDLL("user32")
        hwnd = ctypes.c_void_p(self.win.winId())
        user.GetClassLongPtrW.restype = user.SendMessageW.restype = ctypes.c_void_p
        for kind,index in ((0,-34),(1,-14)):
            current = user.SendMessageW(hwnd,0x007f,kind,0)
            registered = user.GetClassLongPtrW(hwnd,index)
            self.assertTrue(current and registered)
            image = QImage.fromHICON(registered)
            self.assertFalse(image.isNull())
            self.assertEqual(image.size(),QImage.fromHICON(current).size())
            self.assertEqual(registered,qt._class_icon(image.width()))

    def test_ready_label_and_toggle(self):
        label = self.item("readyLabel")
        self.assertTrue(label.isVisible())
        warning = self.item("motionWarning")
        self.assertTrue(warning.isVisible())
        self.assertEqual(warning.property("text"),
                         "三指未全部确认时也保持手势回位再松手，途中可能掉球。手动停止或故障时不自动回位。")
        self.assertFalse(self.c.ready.get())
        for checked in (True,False):
            self.assertEqual(label.property("text"),"我准备好了！")
            self.click("readyLabel")
            self.assertEqual(self.c.ready.get(),checked)
            self.assertEqual(self.item("tennis").isEnabled(),checked)
        self.c.begin.assert_not_called()

    def test_collapsed_cards_show_generic_labels(self):
        def texts(item):
            if item.isVisible():
                content = item.property("text")
                if isinstance(content,str) and content:
                    yield content
                for child in item.childItems():
                    yield from texts(child)
        values = list(texts(self.win.contentItem()))
        self.assertEqual(values.count("其他信息"), 3)
        self.assertIn("更多设置", values)
        for phrase in ("偏移", "右移", "力矩上限", "三指反馈", "十字为框心", "抓取 Z"):
            self.assertNotIn(phrase, " ".join(values))
        self.click("offsetToggle_tennis")
        QTest.qWait(350)
        details = list(texts(self.item("offsetToggle_tennis")))
        self.assertTrue(any("mm" in value for value in details))

    def test_offset_cards_expand_separately_at_minimum_size(self):
        self.win.resize(1050,704)
        QTest.qWait(120)
        self.click("arm_check")
        self.assertTrue(self.c.ready.get())
        keys = ("baseball","tennis","pingpong")
        expanded = set()
        bounds = self.win.contentItem().boundingRect()

        def check_grids():
            for key in keys:
                grid = self.item("offsetGrid_"+key,required=False)
                shown = grid is not None and grid.isVisible() and grid.height()>0
                self.assertEqual(shown,key in expanded,key)
                if shown:
                    self.assertGreater(grid.width(),0)
                    self.assertTrue(bounds.contains(grid.mapRectToScene(grid.boundingRect())),key)

        check_grids()
        for key in keys + ("tennis","baseball","pingpong"):
            with self.subTest(key=key,opening=key not in expanded):
                self.click("offsetToggle_"+key)
                QTest.qWait(350)
                expanded.symmetric_difference_update({key})
                check_grids()
                self.assertTrue(self.c.ready.get())
                self.c.begin.assert_not_called()
                self.c.apply_offsets.assert_not_called()
                self.c.settings.save_btn.command.assert_not_called()

    def test_interlocks(self):
        self.click("tennis")
        self.c.begin.assert_not_called()
        self.click("arm_check")
        self.click("tennis")
        self.c.begin.assert_called_once_with("tennis")
        self.c.shown.at = 25.
        self.c.controls()
        self.board.publish()
        self.assertFalse(self.item("tennis").isEnabled())
        self.assertFalse(self.c.ready.get())

    def test_keyboard_stop_while_running(self):
        self.c.job = object()
        self.c.controls()
        self.board.publish()
        self.assertFalse(self.item("slider1").isEnabled())
        self.click("cancel_btn")
        QTest.keyClick(self.win,Qt.Key_Escape)
        self.assertEqual(self.c.stop.call_count,2)

    def test_qml_offset_modal(self):
        self.click("edit_offsets")
        self.assertTrue(self.board.editor["active"])
        self.click("offset1")
        QTest.keyClick(self.win,Qt.Key_A,Qt.ControlModifier)
        QTest.keyClick(self.win,Qt.Key_7)
        self.assertEqual(self.board.editor["fields"][1],"7")
        QTest.keyClick(self.win,Qt.Key_Escape)
        self.assertFalse(self.board.editor)
        self.c.apply_offsets.assert_not_called()
        self.c.stop.assert_not_called()

    def test_real_slider_and_field(self):
        self.click("input6")
        QTest.keyClick(self.win,Qt.Key_A,Qt.ControlModifier)
        QTest.keyClick(self.win,Qt.Key_0)
        self.assertFalse(self.c.settings.valid)
        self.assertFalse(self.item("save").isEnabled())
        QTest.mousePress(self.win,Qt.LeftButton,Qt.NoModifier,self.pos("slider6",.3))
        QTest.mouseMove(self.win,self.pos("slider6",1.))
        QTest.mouseRelease(self.win,Qt.LeftButton,Qt.NoModifier,self.pos("slider6",1.))
        self.assertEqual(self.c.settings.rows["fingers"].value.get(),qt.ps.SPEEDS[-1].high)
        self.click("mode1")
        self.assertTrue(self.c.settings.accel.get())
        self.assertFalse(self.item("slider6").isEnabled())

    def test_render_minimum(self):
        self.win.resize(1050,704)
        QTest.qWait(120)
        self.assertFalse(self.win.grabWindow().isNull())
        for name in ("arm_check","cancel_btn","slider5","slider6","auto_btn","tennis"):
            self.assertTrue(self.win.contentItem().boundingRect().contains(self.pos(name)))
        self.assertGreater(self.item("slider6").height(),23)
