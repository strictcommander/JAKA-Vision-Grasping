"""只在临时目录和隐藏的 Tk 面板上核验运行参数，不启动相机或控制器。"""

from pathlib import Path
from tempfile import TemporaryDirectory
import tkinter as tk
import unittest
from unittest.mock import patch

from pick_app import Console
import pick_settings as ps


class SettingsTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.root = tk.Tk()
        cls.root.withdraw()
        cls.addClassCleanup(cls.root.destroy)

    def setUp(self):
        temp = self.enterContext(TemporaryDirectory())
        self.directory = Path(temp)
        self.path = self.directory / ps.FILENAME
        self.error = self.enterContext(patch.object(ps.messagebox, "showerror"))

    def panel(self, scale=1.):
        ui = Console.__new__(Console)
        ui.root, ui.scale, ui.directory = self.root, scale, self.directory
        card = tk.Frame(self.root, bg="white")
        card.pack()
        self.addCleanup(card.destroy)
        ui.settings = ps.build_settings(ui, card)
        return ui

    @staticmethod
    def type_value(row, text):
        row.entry.delete(0, tk.END)
        row.entry.insert(0, text)

    def test_defaults_and_mode_switch(self):
        ui = self.panel()
        panel = ui.settings
        self.assertFalse(self.path.exists())
        self.assertEqual(ps.read_speeds(ui), (ps.arm.MotionSpeed(), ps.arm.MotionSpeed(), 2.))
        self.assertEqual(len(ui.scales), 7)
        self.type_value(panel.rows["out_linear"], "317")
        self.assertEqual(ui.scales[0].get(), 317)
        ui.scales[6].set(3.7)
        self.assertEqual(panel.rows["fingers"].text.get(), "3.7")
        panel.toggle.invoke()
        self.assertEqual(len(ui.scales), 7)
        self.assertEqual([s.cget("to") for s in ui.scales[:6]], [1000, 360, 1000, 360, 1000, 1000])
        self.assertEqual(ui.scales[0].get(), 40)
        self.assertEqual(ui.scales[6].cget("state"), "disabled")
        self.assertEqual(panel.rows["fingers"].entry.cget("state"), "disabled")
        ui.scales[0].set(73)
        panel.toggle.invoke()
        self.assertEqual(ui.scales[0].get(), 317)
        self.assertEqual(ui.scales[6].cget("state"), "normal")
        self.assertEqual(ui.scales[6].get(), 3.7)
        self.assertEqual(ui.out_linear_accel.get(), 73.)
        self.assertFalse(self.path.exists())

    def test_save_and_reopen_both_groups(self):
        ui = self.panel()
        panel = ui.settings
        for field, value in zip(ps.SPEEDS, (201, 31, 91, 10, 26, 27, 2.3), strict=True):
            self.type_value(panel.rows[field.name], str(value))
        panel.toggle.invoke()
        for field, value in zip(ps.ACCELS, (61, 13, 51, 12, 31, 33), strict=True):
            self.type_value(panel.rows[field.name], str(value))
        panel.save_btn.invoke()
        self.error.assert_not_called()
        self.assertEqual(list(self.directory.iterdir()), [self.path])
        expected = (ps.arm.MotionSpeed(201, 31, 26, 27, 61, 13, 31, 33),
                    ps.arm.MotionSpeed(91, 10, 26, 27, 51, 12, 31, 33), 2.3)
        self.assertEqual(ps.read_speeds(ui), expected)
        self.assertEqual(ps.read_speeds(self.panel()), expected)

    def test_extended_acceleration_ranges_keep_existing_values_until_saved(self):
        ui = self.panel()
        previous = (80, 20, 73, 11, 40, 27)
        values = ui.settings.values()
        values.update({f.name:v for f,v in zip(ps.ACCELS, previous, strict=True)})
        ps.save_settings(self.directory, values)
        saved = self.path.read_text(encoding="utf-8")
        ui = self.panel()
        ui.settings.toggle.invoke()
        self.assertEqual(tuple(s.get() for s in ui.scales[:6]), previous)
        self.assertEqual(self.path.read_text(encoding="utf-8"), saved)
        maxima = (1000, 360, 1000, 360, 1000, 1000)
        for f, maximum in zip(ps.ACCELS, maxima, strict=True):
            row = ui.settings.rows[f.name]
            self.assertEqual(row.span.cget("text"), f"1–{maximum}")
            row.scale.set(maximum)
            self.assertEqual(row.entry.get(), str(maximum))
        ui.settings.save_btn.invoke()
        self.error.assert_not_called()
        reopened = self.panel()
        self.assertEqual([s.cget("to") for s in reopened.scales[:6]], [1000, 180, 1000, 180, 30, 30])
        maximum = ps.arm.MotionSpeed(linear_accel=1000, wrist_accel=360, down_accel=1000, up_accel=1000)
        self.assertEqual(ps.read_speeds(reopened), (maximum, maximum, 2.))
        reopened.settings.toggle.invoke()
        self.assertEqual(tuple(s.get() for s in reopened.scales[:6]), maxima)

    def test_invalid_input_never_clamps_or_saves(self):
        ui = self.panel()
        panel = ui.settings
        for field in ps.FIELDS:
            if field == ps.ACCELS[0]:
                panel.toggle.invoke()
            row = panel.rows[field.name]
            for bad in ("", "NaN", "1e2", "4.01", str(field.low-1), str(int(field.high)+1)):
                with self.subTest(name=field.name, text=bad):
                    self.type_value(row, bad)
                    self.assertFalse(ps.settings_ready(ui, True))
                    self.assertEqual(panel.save_btn.cget("state"), "disabled")
                    self.assertEqual(panel.toggle.cget("state"), "disabled")
                    with self.assertRaises(ValueError):
                        ps.read_speeds(ui)
                    self.assertEqual(row.value.get(), field.default)
                    panel.save()
                    self.assertFalse(self.path.exists())
            for value in (field.low, field.high, field.default):
                self.type_value(row, f"{value:g}")
                self.assertTrue(ps.settings_valid(ui))
                self.assertEqual(row.scale.get(), value)

    def test_disable_all_controls_while_running(self):
        ui = self.panel()
        panel = ui.settings
        for _ in range(2):
            ps.settings_ready(ui, False)
            for row in panel.rows.values():
                self.assertEqual(row.entry.cget("state"), "disabled")
                self.assertEqual(row.scale.cget("state"), "disabled")
            self.assertEqual(panel.save_btn.cget("state"), "disabled")
            self.assertEqual(panel.toggle.cget("state"), "disabled")
            ps.settings_ready(ui, True)
            self.assertEqual(ui.scales[0].cget("state"), "normal")
            panel.toggle.invoke()

    def test_bad_file_blocks_motion_until_repaired(self):
        initial = ps.load_settings(self.directory)
        self.path.write_text('{"out_linear": 1}', encoding="utf-8")
        ui = self.panel()
        self.assertFalse(ps.settings_ready(ui, True))
        with self.assertRaises(ValueError):
            ps.read_speeds(ui)
        self.assertEqual(self.path.read_text(encoding="utf-8"), '{"out_linear": 1}')
        ps.save_settings(self.directory, dict(initial, out_linear=45))
        ui.settings.save_btn.invoke()
        self.assertTrue(ps.settings_valid(ui))
        self.assertEqual(ps.read_speeds(ui)[0].linear, 45)

    def test_invalid_or_failed_save_preserves_previous_file(self):
        ui = self.panel()
        ui.settings.save_btn.invoke()
        initial = self.path.read_bytes()
        for key, bad in (("up_accel", True), ("down_accel", 40.5), ("out_wrist_accel", -1),
                         ("up_accel", 1001), ("back_wrist_accel", 361), ("back_linear_accel", 1001),
                         ("fingers", float("nan")), ("fingers", 2.23)):
            with self.assertRaises(ValueError):
                ps.save_settings(self.directory, dict(ui.settings.values(), **{key: bad}))
        ui.out_linear.set(428)
        with patch.object(Path, "replace", side_effect=PermissionError("不可写")):
            ui.settings.save_btn.invoke()
        self.error.assert_called_once()
        self.assertEqual(self.path.read_bytes(), initial)
        self.assertEqual(list(self.directory.iterdir()), [self.path])

    def test_panel_size(self):
        for scale in (.7, .8, .9, 1., 1.25, 1.5, 2.):
            ui = self.panel(scale)
            for _ in range(2):
                with self.subTest(scale=scale, accel=ui.settings.accel.get()):
                    self.root.update_idletasks()
                    frame = ui.settings.frame
                    self.assertLessEqual(frame.winfo_reqwidth(), ui.p(345))
                    self.assertLessEqual(frame.winfo_reqheight() + 2*ui.p(2), ui.p(195))
                    self.assertEqual(len([row for row in ui.settings.rows.values() if row.scale.grid_info()]), 7)
                    ui.settings.toggle.invoke()
