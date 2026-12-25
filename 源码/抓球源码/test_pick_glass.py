"""只构建离屏界面，模拟鼠标操作，不初始化相机或机器人。"""

from pathlib import Path
from tempfile import TemporaryDirectory
import tkinter as tk
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import numpy as np

import pick_app as app


class GlassTests(unittest.TestCase):
    def setUp(self):
        ui = self.ui = app.Console.__new__(app.Console)
        ui.directory = Path(self.enterContext(TemporaryDirectory()))
        ui.root = tk.Tk()
        ui.root.withdraw()
        self.addCleanup(ui.root.destroy)
        ui.root.overrideredirect(True)
        ui.root.geometry("1430x856+5000+5000")
        self.errors = []
        ui.root.report_callback_exception = lambda _, exc, tb: self.errors.append(exc)
        ui.scale = 1.
        ui.ready = tk.BooleanVar(ui.root, False)
        ui.begin = Mock(return_value=None)
        ui.stop = Mock(return_value=None)
        ui.job = ui.shown = None
        ui.stopping = ui.closing = False
        ui.warning = ui.link_note = ui.route_note = ""
        ui.offsets = app.DEFAULTS
        # 缩放窗口会触发预览重绘，给它和实拍帧相同的尺寸及网格结构。
        grid = np.indices((4,4))[::-1].transpose(1,2,0)*180 + (360,90)
        vision = SimpleNamespace(grid_px=grid,outer_px=grid[[0,0,3,3],[0,3,3,0]],
                                 inner_px=grid[[[0,3],[0,3],[1,1],[2,2]],
                                               [[1,1],[2,2],[0,3],[0,3]]])
        ui.data = ({}, vision, {})
        ui.layout()
        ui.root.deiconify()
        ui.root.update()
        self.enterContext(patch.object(app, "monotonic", return_value=10.))
        self.enterContext(patch("pick_task.monotonic", return_value=10.))
        ball = SimpleNamespace(cell=5, inside=True, stable=True, table_xy=(0., 0.))
        ui.shown = SimpleNamespace(at=10., locked=False, issues=(), balls={"tennis": ball},
                                   frame=np.zeros((720,1280,3),dtype=np.uint8))
        ui.controls()
        ui.root.update()

    def tearDown(self):
        self.ui.root.update()
        self.assertEqual(self.errors, [])

    def drag(self, scale, target):
        x, y = scale.coords()
        end, _ = scale.coords(target)
        self.assertTrue(scale.face.winfo_viewable())
        scale.face.event_generate("<Enter>", x=x, y=y)
        scale.face.event_generate("<Motion>", x=x, y=y)
        scale.face.event_generate("<ButtonPress-1>", x=x, y=y)
        scale.face.event_generate("<B1-Motion>", x=end, y=y)
        scale.face.event_generate("<ButtonRelease-1>", x=end, y=y)
        self.ui.root.update()

    def test_stop_button_after_state_changes(self):
        ui = self.ui
        button = ui.cancel_btn
        button.invoke()
        ui.stop.assert_not_called()
        for _ in range(2):
            ui.job = object()
            ui.controls()
            ui.root.update()
            button.event_generate("<Enter>", x=15, y=15)
            button.event_generate("<ButtonPress-1>", x=15, y=15)
            ui.controls()
            button.event_generate("<ButtonRelease-1>", x=15, y=15)
            ui.job = None
            ui.controls()
            ui.root.update()
            self.assertEqual(button["state"], "disabled")
        self.assertEqual(ui.stop.call_count, 2)

    def test_minimum_window(self):
        ui = self.ui
        ui.root.geometry("1130x740+5000+5000")
        ui.state.configure(text="等待球位稳定  "*18)
        ui.root.update()
        for item in (ui.arm_check, ui.auto_btn, ui.scales[-1], ui.cancel_btn, ui.prep_note):
            self.assertTrue(item.winfo_viewable())
            self.assertGreaterEqual(item.winfo_height(), item.winfo_reqheight())

    def test_entry_then_drag_both_ends(self):
        row = self.ui.settings.rows["out_linear"]
        row.entry.delete(0, tk.END)
        row.entry.insert(0, "317")
        self.ui.root.update()
        self.assertEqual(row.scale.get(), 317)
        for end in (row.field.high, row.field.low):
            self.drag(row.scale, end)
            self.assertEqual(row.value.get(), end)
            self.assertEqual(row.entry.get(), f"{end:g}")

    def test_drag_disabled_during_task(self):
        ui = self.ui
        ui.job = object()
        ui.controls()
        ui.root.update()
        row = ui.settings.rows["down"]
        before = ui.settings.values()
        self.drag(row.scale, row.field.high)
        self.assertEqual(ui.settings.values(), before)

    def test_switch_changes_drag_target_only(self):
        ui = self.ui
        speed = ui.out_wrist.get()
        ui.settings.toggle.invoke()
        ui.root.update()
        row = ui.settings.rows["out_wrist_accel"]
        self.drag(row.scale, row.field.high)
        self.assertEqual(ui.out_wrist_accel.get(), row.field.high)
        self.assertEqual(ui.out_wrist.get(), speed)

    def test_pick_button_requires_confirmation(self):
        ui = self.ui
        button = ui.rows["tennis"][2]
        button.invoke()
        ui.begin.assert_not_called()
        ui.arm_check.invoke()
        button.invoke()
        ui.begin.assert_called_once_with("tennis")

    def test_confirmation_resets_when_frame_expires(self):
        ui = self.ui
        self.assertTrue(ui.arm_check.winfo_viewable())
        ui.arm_check.invoke()
        self.assertTrue(ui.ready.get())
        ui.shown.at = 0.
        ui.controls()
        self.assertFalse(ui.ready.get())
        self.assertEqual(ui.arm_check.cget("state"), "disabled")
        ui.shown.at = 10.
        ui.controls()
        self.assertEqual(ui.arm_check.cget("state"), "normal")
        self.assertEqual(ui.auto_btn.cget("state"), "disabled")
