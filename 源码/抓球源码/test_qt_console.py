"""只测 Qt 与控制器的数据交互。不开窗口，不启动设备，文件只用临时目录。"""

from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, call, patch

import pick_qt as qt
import pick_offsets as offsets
import pick_settings as ps


class DashboardTests(unittest.TestCase):
    def setUp(self):
        self.folder = Path(self.enterContext(TemporaryDirectory()))
        self.enterContext(patch.object(qt.original, "ArmConnection"))
        self.enterContext(patch.object(qt, "ThreadPoolExecutor"))
        self.enterContext(patch.object(qt.original, "monotonic", return_value=53.))
        self.enterContext(patch("pick_task.monotonic", return_value=53.))
        self.alert = self.enterContext(patch.object(qt.Dialogs, "showerror"))
        self.enterContext(patch.object(ps, "messagebox", qt.Dialogs))
        self.ui = qt.Dashboard(self.folder)
        self.c = self.ui.console
        self.c.begin = Mock()
        self.c.record_home = Mock()
        self.c.calibration = Mock()
        self.c.restart = Mock()

    def refresh(self):
        self.c.controls()
        self.ui.publish()

    def prepare(self):
        profiles = {key: SimpleNamespace(z_mm=75., angles_deg=(18., 26., 24.))
                    for key in qt.original.BALLS}
        self.c.data = ({}, None, profiles)
        ball = SimpleNamespace(stable=True, inside=True, cell=5, table_xy=(3., 4.))
        self.c.shown = SimpleNamespace(at=53., locked=False, issues=(), balls={"tennis": ball})
        self.refresh()
        self.ui.action("arm_check")
        self.assertTrue(self.ui.display["ready"])

    def test_slide_and_type_are_synchronous(self):
        self.ui.edit("out_linear", "0317")
        self.assertEqual(self.ui.tuning["rows"][0]["value"], 317)
        self.ui.formatValue("out_linear")
        self.assertEqual(self.ui.tuning["rows"][0]["text"], "317")
        self.ui.slide("fingers", 3.7)
        self.assertEqual(self.ui.tuning["rows"][-1]["text"], "3.7")
        self.assertEqual(self.c.speeds()[2], 3.7)
        self.assertEqual(list(self.folder.iterdir()), [])

    def test_invalid_text_cannot_switch_save_or_move(self):
        self.prepare()
        previous = self.c.speeds()[2]
        for text in ("", "2.21", "NaN", "1000", "1e0"):
            with self.subTest(text=text):
                self.ui.edit("fingers", text)
                self.ui.formatValue("fingers")
                row = self.ui.tuning["rows"][-1]
                self.assertEqual((row["text"], row["value"]), (text, previous))
                self.assertTrue(row["error"])
                self.ui.switchGroup(True)
                self.assertFalse(self.ui.tuning["accel"])
                for name in ("save", "tennis", "auto_btn", "go_home"):
                    self.ui.action(name)
                self.c.begin.assert_not_called()
                self.assertEqual(list(self.folder.iterdir()), [])
        self.ui.slide("fingers", 2.3)
        self.assertTrue(self.ui.display["auto_btn"]["enabled"])

    def test_separate_groups_save_together(self):
        self.ui.slide("out_linear", 253.)
        self.ui.slide("fingers", 3.1)
        self.ui.switchGroup(True)
        self.assertFalse(self.ui.tuning["rows"][-1]["enabled"])
        self.ui.edit("fingers", "4.2")
        self.ui.slide("out_linear", 199.)
        self.ui.slide("out_linear_accel", 78.)
        self.ui.switchGroup(False)
        self.ui.action("save")
        restored = qt.Dashboard(self.folder).console.speeds()
        self.assertEqual(restored, self.c.speeds())
        outgoing, _, fingers = restored
        self.assertEqual((outgoing.linear, outgoing.linear_accel, fingers), (253., 78., 3.1))

    def test_invalid_parameter_file_needs_explicit_reload(self):
        values = ps.load_settings(self.folder)
        path = self.folder / ps.FILENAME
        path.write_text("{}", encoding="utf-8")
        other = qt.Dashboard(self.folder)
        self.assertFalse(other.console.settings.valid)
        self.assertTrue(all(not row["enabled"] for row in other.tuning["rows"]))
        self.assertEqual(other.tuning["save"]["text"], "重读运行参数")
        self.assertEqual(path.read_text(encoding="utf-8"), "{}")
        ps.save_settings(self.folder, dict(values, down=17.))
        other.action("save")
        self.assertEqual(other.console.speeds()[0].down, 17.)
        self.assertEqual(other.tuning["save"]["text"], "保存为默认值")

    def test_parameter_file_changed_externally(self):
        external = dict(ps.load_settings(self.folder), down=13.)
        ps.save_settings(self.folder, external)
        self.ui.edit("down", "17")
        self.ui.action("save")
        self.alert.assert_called_once()
        self.assertEqual(ps.load_settings(self.folder), external)

    def test_offset_drafts_and_cancel(self):
        self.prepare()
        self.ui.action("edit_offsets")
        self.assertFalse(self.ui.display["ready"])
        self.ui.offset(7, "-1.3")
        self.ui.choose("tennis")
        self.ui.offset(1, "4.5")
        self.ui.resetOffsets()
        self.assertEqual(self.ui.editor["fields"], self.ui.numbers(offsets.DEFAULTS["tennis"]))
        self.ui.choose("baseball")
        self.assertEqual(self.ui.editor["fields"][7], "-1.3")
        self.ui.action("arm_check")
        self.ui.action("tennis")
        self.c.begin.assert_not_called()
        self.ui.cancelEditor()
        self.assertFalse(self.ui.editor)
        self.assertFalse(self.ui.display["ready"])
        self.assertEqual(list(self.folder.iterdir()), [])

    def test_card_shows_committed_offsets_only_for_current_cell(self):
        self.prepare()
        self.c.offsets = dict(offsets.DEFAULTS, tennis=offsets.Offset(tuple(range(-4, 5)), -1.2))
        self.refresh()
        def tennis():
            return next(b["offset"] for b in self.ui.display["balls"] if b["key"]=="tennis")

        self.assertEqual(tennis(), dict(right=list(range(-4, 5)), down=-1.2, cell=5))
        self.ui.action("edit_offsets")
        self.ui.choose("tennis")
        self.ui.offset(4,"12.3")
        self.ui.publish()
        self.assertEqual(tennis()["right"][4], 0)
        self.ui.cancelEditor()
        self.c.shown.balls["tennis"].inside = False
        self.ui.publish()
        self.assertIsNone(tennis()["cell"])
        self.c.shown.balls["tennis"].inside = True
        self.c.shown.at = 50.
        self.ui.publish()
        self.assertIsNone(tennis()["cell"])
        self.c.offsets = None
        self.ui.publish()
        self.assertIsNone(tennis())

    def test_pose_caption_keeps_angles_only(self):
        self.prepare()
        home = dict(actual_position=(10, 20, 30, -179.05, 27.8, 39.95))
        session = SimpleNamespace(saved_at="2026-12-25T21:10:04", result={"check_mm": 3.379})
        with patch.object(qt.original, "frame", return_value=(2, 1)), \
             patch.object(qt.original, "confirmed_over_limit", return_value=False), \
             patch.object(self.c, "draw"):
            self.c.loaded((home, SimpleNamespace(session=session), self.c.data[2]))
        self.ui.publish()
        self.assertEqual(self.ui.display["rpy"]["text"], "姿态 -179.05° / 27.80° / 39.95°")
        self.assertIn("验证误差 3.379 mm", self.ui.display["meta"]["text"])

    def test_main_display_shows_task_without_tuning_values(self):
        self.prepare()
        self.assertEqual(self.ui.display["route"]["text"], "")
        self.c.route_note = "网球   ·   第 5 格   ·   右移 5 mm   ·   抓取 Z 70.000 mm"
        self.c.active_log = SimpleNamespace(info=("抓球", "网球", 5))
        self.refresh()
        text = self.ui.display["route"]["text"]
        self.assertIn("网球", text)
        self.assertIn("第 5 格", text)
        self.assertNotIn("mm", text)
        self.assertNotIn("抓取 Z", text)
        self.c.active_log.info = ("自动抓取", "", None)
        self.c.route_note = "自动抓取    棒球 → 网球 → 乒乓球"
        self.refresh()
        self.assertEqual(self.ui.display["route"]["text"], self.c.route_note)

    def test_offset_validates_hidden_tabs_and_saves_all_cells(self):
        self.prepare()
        self.ui.action("edit_offsets")
        self.ui.offset(0, "31")
        self.ui.choose("pingpong")
        self.ui.offset(9, "-2.5")
        self.assertEqual(self.ui.editor["z"], "77.500 mm")
        self.ui.commit()
        self.assertTrue(self.ui.editor["error"])
        self.assertEqual(list(self.folder.iterdir()), [])
        self.ui.choose("baseball")
        self.ui.offset(0, "12.3")
        self.ui.commit()
        saved = offsets.load_offsets(self.folder)
        self.assertFalse(self.ui.editor)
        self.assertEqual(saved, self.c.offsets)
        self.assertEqual(saved["baseball"].right(1), 12.3)
        self.assertEqual(saved["pingpong"].down_mm, -2.5)
        self.assertEqual(saved["tennis"], offsets.DEFAULTS["tennis"])
        cards = {b["key"]:b["offset"] for b in self.ui.display["balls"]}
        self.assertEqual(cards["baseball"]["right"][0], 12.3)
        self.assertEqual(cards["pingpong"]["down"], -2.5)
        self.assertNotIn("偏移", self.ui.display["state"]["text"])
        self.assertIn("77.500", self.c.rows["pingpong"][0].data["text"])

    def test_offset_conflict_preserves_draft_and_external_file(self):
        self.prepare()
        self.ui.action("edit_offsets")
        self.ui.offset(1, "7.8")
        external = dict(offsets.DEFAULTS, tennis=offsets.Offset((2.,) * 9, 1.))
        offsets.save_offsets(self.folder, external)
        self.ui.commit()
        self.alert.assert_called_once()
        self.assertEqual(self.ui.editor["fields"][1], "7.8")
        self.assertEqual(offsets.load_offsets(self.folder), external)

    def test_only_visible_and_confirmed_targets_can_be_selected(self):
        self.ui.action("arm_check")
        self.ui.action("go_home")
        self.ui.action("auto_btn")
        self.c.begin.assert_not_called()
        self.prepare()
        for name in ("baseball", "tennis", "pingpong", "go_home", "auto_btn"):
            self.ui.action(name)
        self.assertEqual(self.c.begin.call_args_list, [call("tennis"), call(None), call("auto")])

    def test_locked_or_stale_frame_revokes_confirmation(self):
        for locked, at in ((True, 53.), (False, 51.)):
            self.prepare()
            self.c.shown.locked, self.c.shown.at = locked, at
            self.refresh()
            self.assertFalse(self.ui.display["ready"])
            self.assertFalse(self.ui.display["arm_check"]["enabled"])
            self.ui.action("tennis")
            self.c.begin.assert_not_called()

    def test_home_requires_only_arm(self):
        self.c.standby = Mock()
        self.c.standby.status.return_value = True, False, "", ""
        self.prepare()
        for name in ("tennis", "auto_btn", "go_home"):
            self.ui.action(name)
        self.c.begin.assert_called_once_with(None)

    def test_running_locks_settings_and_keeps_stop_available(self):
        self.prepare()
        previous = self.c.speeds()
        self.c.job = object()
        self.refresh()
        self.assertFalse(self.ui.display["ready"])
        self.assertTrue(self.ui.display["cancel_btn"]["enabled"])
        self.ui.edit("down", "17")
        self.ui.slide("fingers", 3.4)
        self.ui.switchGroup(True)
        self.assertEqual(self.c.speeds(), previous)
        self.assertFalse(self.ui.tuning["accel"])
        for name in ("save", "tennis", "go_home", "auto_btn", "record", "calibrate", "reload", "edit_offsets"):
            self.ui.action(name)
        for callback in (self.c.begin, self.c.record_home, self.c.calibration, self.c.restart):
            callback.assert_not_called()
        self.assertIsNone(self.ui.draft)
        self.assertEqual(list(self.folder.iterdir()), [])
        self.ui.action("cancel_btn")
        self.assertTrue(self.c.cancel.is_set())


if __name__ == "__main__":
    unittest.main()
