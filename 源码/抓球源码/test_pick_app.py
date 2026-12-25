"""离线检查九宫格选球、自动抓放和停止操作，不创建窗口，不连接设备。"""
from concurrent.futures import Future
from queue import SimpleQueue
from threading import Event
from types import SimpleNamespace
from unittest import TestCase
from unittest.mock import Mock, patch

import pick_app as app
from ball_vision import Ball
from pick_task import visible


class PickUITest(TestCase):
    def setUp(self):
        c = self.ui = app.Console.__new__(app.Console)
        c.directory = "标定结果"
        c.connection = Mock()
        c.io_pool = Mock()
        c.job = c.stream = None
        c.closing = c.stopping = c.recording = c.failed = False
        c.warning = c.link_note = c.route_note = ""
        c.logs_btn = Mock()
        c.log_issue, c.active_log = "", None
        c.preparing = c.attempted = None
        c.prep_cancel = Event()
        c.routes = {}
        c.prep_note, c.auto_btn = Mock(), Mock()
        c.cancel = Event()
        c.fixed_positions = None
        c.events = SimpleQueue()
        c.offsets = app.DEFAULTS
        profiles = {k:SimpleNamespace(z_mm=z,drive_setting=200,angles_deg=(1,2,3))
                    for k,z in zip(app.BALLS, (75.361,74.712,63.595))}
        c.data = ({}, SimpleNamespace(session=object()), profiles)
        c.scale = 1.
        c.shown = c.scene = SimpleNamespace(at=10., balls={"tennis": self.ball(8)}, issues=(), locked=False)
        c.ready = Mock()
        c.ready.get.return_value = False
        c.ready.set.side_effect = lambda value: setattr(c.ready.get, "return_value", value)
        c.out_linear, c.out_wrist = Mock(), Mock()
        c.back_linear, c.back_wrist = Mock(), Mock()
        c.fingers = Mock()
        c.down, c.up = Mock(), Mock()
        c.down.get.return_value = c.up.get.return_value = 10.
        c.out_linear.get.return_value, c.out_wrist.get.return_value = 200., 30.
        c.back_linear.get.return_value, c.back_wrist.get.return_value = 72., 9.
        c.fingers.get.return_value = 1.3
        for name in ("calibrate reload edit_offsets record go_home arm_check cancel_btn "
                     "state messages route tip root pool").split():
            setattr(c, name, Mock())
        c.rows = {key:(Mock(), Mock(), Mock()) for key in app.BALLS}
        c.locations = {key:Mock() for key in app.BALLS}
        c.scales = [Mock() for _ in range(7)]
        c.settings = Mock(valid=True)
        c.settings.values.side_effect = lambda: {
            **{k:getattr(c,k).get() for k in ("out_linear","out_wrist","back_linear","back_wrist","up","down","fingers")},
            "out_linear_accel":40.,"back_linear_accel":40.,"up_accel":40.,"down_accel":40.,
            "out_wrist_accel":10.,"back_wrist_accel":10.}
        def enable(on):
            for field in c.scales:
                field.config(state="normal" if on else "disabled")
        c.settings.set_enabled.side_effect = enable
        c.pool.submit.return_value = Future()
        for name in ("Task", "Thread", "monotonic", "visible"):
            replacement = patch.object(app, name)
            setattr(self, name, replacement.start())
            self.addCleanup(replacement.stop)
        self.monotonic.return_value = 10.
        self.visible.side_effect = lambda scene, key: visible(scene, key, now=self.monotonic())
        self.offset_file = self.enterContext(patch.object(app,"load_offsets",side_effect=lambda _:c.offsets))

    @staticmethod
    def ball(cell):
        row, col = divmod(cell-1, 3)
        return Ball((0, 0), (), (-16+65*col, 143-65*row), (0, 0), .94, True, True, cell)

    def state(self, button):
        return button.config.call_args.kwargs["state"]

    def test_empty_hand_check(self):
        c = self.ui
        c.controls()
        self.assertEqual(self.state(c.rows["tennis"][2]), "disabled")
        c.begin("tennis")
        c.pool.submit.assert_not_called()
        c.ready.set(True)
        c.controls()
        self.assertEqual(self.state(c.rows["tennis"][2]), "normal")
        self.assertEqual(self.state(c.rows["baseball"][2]), "disabled")

    def test_auto_uses_pending_plans_and_shared_stop(self):
        c = self.ui
        self.enterContext(patch("pick_task.monotonic",return_value=10.))
        auto = self.enterContext(patch.object(app,"Automatic"))
        log = self.enterContext(patch.object(app, "RunLog"))
        c.stream = Future()
        c.scene.balls = {key:self.ball(i) for key,i in zip(app.ORDER,(1,3,9))}
        c.controls()
        self.assertEqual(self.state(c.auto_btn),"disabled")
        c.precheck()
        preparing = c.preparing
        c.pool.submit.assert_called_once_with(auto.return_value.prepare,c.scene,c.routes)
        c.pool.submit.return_value = Future()
        c.ready.set(True)
        c.controls()
        self.assertEqual(self.state(c.auto_btn),"normal")
        c.down.get.return_value, c.up.get.return_value = 27., 23.
        c.begin("auto")
        self.assertTrue(log.call_args.kwargs["automatic"])
        self.assertIsNone(c.preparing)
        self.assertIs(c.cancel,c.prep_cancel)
        self.assertFalse(preparing.cancelled())
        self.assertEqual(auto.call_args.args[4],
            (app.MotionSpeed(200,30,27,23),app.MotionSpeed(72,9,27,23),1.3))
        c.pool.submit.assert_called_with(auto.return_value.automatic,c.routes,preparing)
        self.Task.assert_not_called()
        self.assertEqual(self.state(c.auto_btn),"disabled")
        c.stop()
        self.assertTrue(c.prep_cancel.is_set())

    def test_preplan_visible_balls_and_moved_from_original(self):
        from dataclasses import replace
        from pick_auto import Route
        c = self.ui
        self.enterContext(patch("pick_task.monotonic",return_value=10.))
        self.enterContext(patch.object(app,"Automatic"))
        c.stream = Future()
        c.precheck()
        c.pool.submit.assert_called_once()
        c.preparing.set_result({"tennis":Route(c.scene.balls["tennis"].table_xy,None,None,8)})
        c.pool.submit.reset_mock()
        c.pool.submit.return_value = Future()
        c.scene.balls = {key:self.ball(i) for key,i in zip(app.ORDER,(1,3,9))}
        c.precheck()
        routes = {k:Route(b.table_xy,None,None) for k,b in c.scene.balls.items()}
        c.preparing.set_result(routes)
        c.precheck()
        self.assertIs(c.routes,routes)
        ball = c.scene.balls["tennis"]
        x,y = ball.table_xy
        for dx in (1,2,2.9,3):
            c.scene.balls["tennis"] = replace(ball,table_xy=(x+dx,y))
            c.precheck()
            self.assertEqual(c.pool.submit.call_count, 1 if dx < 3 else 2)

    def test_each_cell(self):
        c = self.ui
        c.ready.set(True)
        for key in app.BALLS:
            for cell in range(1, 10):
                c.scene.balls = {key:self.ball(cell)}
                c.controls()
                self.assertEqual(c.locations[key].config.call_args.kwargs["text"], f"第 {cell} 格")
                for name, row in c.rows.items():
                    self.assertEqual(self.state(row[2]), "normal" if name == key else "disabled")

    def test_selected_ball_is_exclusive(self):
        c = self.ui
        c.ready.set(True)
        c.begin("tennis")
        self.assertEqual(self.Task.call_args.args[4], (app.MotionSpeed(200.,30.), app.MotionSpeed(72.,9.), 1.3))
        self.assertIn("第 8 格", c.route_note)
        c.pool.submit.assert_called_once_with(self.Task.return_value.pick, "tennis", c.shown.balls["tennis"])
        self.assertIs(c.job, c.pool.submit.return_value)
        self.Thread.return_value.start.assert_called_once()
        self.assertFalse(c.ready.get())
        self.assertEqual(self.state(c.cancel_btn), "normal")
        for button in (c.go_home,c.arm_check,c.record,c.calibrate,c.reload,c.edit_offsets,*c.scales):
            self.assertEqual(self.state(button), "disabled")
        c.begin(None)
        c.begin("tennis")
        c.begin("baseball")
        c.pool.submit.assert_called_once()

    def test_right_column_banner_and_selected_target(self):
        c = self.ui
        c.scene.balls = {"baseball":self.ball(9)}
        c.controls()
        self.assertIn("棒球第 9 格右移 20 mm",c.route.config.call_args.kwargs["text"])
        self.assertEqual(self.state(c.edit_offsets),"normal")
        c.ready.set(True)
        c.begin("baseball")
        self.assertIn("右移 20 mm",c.route_note)
        self.assertIn("70.361 mm",c.route_note)
        self.assertIs(self.Task.call_args.kwargs["offsets"],c.offsets)
        with patch.object(app,"save_offsets") as save:
            with self.assertRaises(ValueError):
                c.apply_offsets(app.DEFAULTS)
            save.assert_not_called()

    def test_set_offsets_then_pick_keeps_readouts_and_task_in_sync(self):
        c = self.ui
        c.scene.balls = {"pingpong":self.ball(3)}
        updated = dict(app.DEFAULTS, pingpong=app.Offset((2.,2.,-1.5,2.,2.,0.,1.,2.,3.),1.5))
        c.ready.set(True)
        with patch.object(app,"load_offsets",return_value=c.offsets), patch.object(app,"save_offsets") as save:
            c.apply_offsets(updated)
            save.assert_called_once_with(c.directory,updated)
        self.assertFalse(c.ready.get())
        self.assertIn("62.095 mm",c.rows["pingpong"][0].config.call_args.kwargs["text"])
        self.assertIn("力矩上限 205",c.rows["pingpong"][0].config.call_args.kwargs["text"])
        self.assertEqual(c.data[2]["pingpong"].drive_setting,200)
        self.assertEqual(c.data[2]["pingpong"].z_mm,63.595)
        c.ready.set(True)
        c.begin("pingpong")
        self.assertIn("左移 1.5 mm",c.route_note)
        self.assertIn("62.095 mm",c.route_note)
        self.assertEqual(self.Task.call_args.kwargs["offsets"],updated)

    def test_write_failure_or_external_change_keeps_displayed_values(self):
        c = self.ui
        updated = dict(app.DEFAULTS, baseball=app.Offset((7.,)*9,1.))
        with patch.object(app,"load_offsets",return_value=updated), patch.object(app,"save_offsets") as save:
            with self.assertRaises(ValueError):
                c.apply_offsets(updated)
            save.assert_not_called()
        with patch.object(app,"load_offsets",return_value=c.offsets), patch.object(app,"save_offsets",side_effect=OSError):
            with self.assertRaises(OSError):
                c.apply_offsets(updated)
        self.assertEqual(c.offsets,app.DEFAULTS)

    def test_external_change_before_click_does_not_run_an_old_plan(self):
        c = self.ui
        c.ready.set(True)
        self.offset_file.side_effect = None
        self.offset_file.return_value = dict(app.DEFAULTS,tennis=app.Offset((0.,)*9,1.))
        c.begin("tennis")
        self.Task.assert_not_called()
        self.assertIn("重新读取",c.state.config.call_args.kwargs["text"])

    def test_one_click_keeps_communication_visible_without_prompt(self):
        c = self.ui
        c.ready.set(True)
        c.begin("tennis")
        self.assertFalse(hasattr(c,"confirm"))
        self.assertFalse(hasattr(c,"resume"))
        self.assertEqual(len(self.Task.call_args.args),8)
        self.assertIs(self.Task.call_args.args[7](),c.scene)
        c.report("通信暂停，等待反馈。")
        c.tick()
        self.assertIn("通信暂停",c.tip.config.call_args.kwargs["text"])
        c.report("通信恢复，已收到反馈。")
        c.tick()
        self.assertIn("通信恢复",c.tip.config.call_args.kwargs["text"])
        self.assertFalse(c.cancel.is_set())
        self.assertEqual(self.state(c.cancel_btn),"normal")

    def test_fixed_positions_are_preview_only_until_fresh_detection(self):
        c = self.ui
        c.ready.set(True)
        c.begin("tennis")
        self.Task.call_args.kwargs["lock_view"](c.scene.balls)
        c.scene.locked=True
        self.visible.reset_mock()
        c.controls()
        self.visible.assert_not_called()
        self.assertIn("已锁定",c.rows["tennis"][1].config.call_args.kwargs["text"])
        c.job.set_result("完成")
        c.tick()
        self.assertIsNone(c.fixed_positions)
        self.assertEqual(self.state(c.arm_check),"disabled")
        c.ready.set(True)
        c.begin("tennis")
        self.assertIsNone(c.job)
        c.scene.locked=False
        c.ready.set(True)
        c.controls()
        self.assertEqual(self.state(c.rows["tennis"][2]),"normal")

    def test_unconfirmed_return_is_visible_and_does_not_start_another_task(self):
        c = self.ui
        c.ready.set(True)
        c.begin("tennis")
        c.lock_view(c.scene.balls)
        c.job.set_result(app.UnconfirmedReturn("网球未确认抓稳，已沿原路回到初始位置并松手。"))
        c.tick()
        self.assertEqual(c.state.config.call_args.kwargs["fg"], app.GOLD)
        self.assertIsNone(c.fixed_positions)
        self.assertIsNone(c.job)
        self.assertFalse(c.ready.get())
        self.assertFalse(c.failed)
        c.pool.submit.assert_called_once()

    def test_stop_then_retry_requires_new_check(self):
        c = self.ui
        c.ready.set(True)
        c.begin("tennis")
        c.lock_view(c.scene.balls)
        c.stop()
        self.assertTrue(self.Task.call_args.args[5].is_set())
        c.job.set_exception(InterruptedError("已停止抓球。"))
        c.tick()
        self.assertIsNone(c.job)
        self.assertIsNone(c.fixed_positions)
        self.assertIn("已停止抓球", c.state.config.call_args.kwargs["text"])
        self.assertEqual(self.state(c.rows["tennis"][2]), "disabled")
        c.ready.set(True)
        c.controls()
        self.assertEqual(self.state(c.rows["tennis"][2]), "normal")

    def test_expired_preview(self):
        c = self.ui
        c.ready.set(True)
        self.monotonic.return_value += app.FRESH + 1
        c.begin("tennis")
        c.pool.submit.assert_not_called()
        self.assertEqual(self.state(c.rows["tennis"][2]), "disabled")

    def test_failed_standby_cleanup_blocks_reload_or_calibration(self):
        c=self.ui
        c.cam, c.draw = Mock(), Mock()
        c.open_cal=c.stopping=True
        c.standby=Mock()
        c.stream=Future()
        c.stream.set_result(None)
        c.cleaning=Future()
        c.cleaning.set_exception(RuntimeError("未能退出"))
        c.tick()
        self.assertIn("未能退出",c.release_error)
        self.assertEqual(self.state(c.reload),"disabled")
        with patch.object(c,"launch_cal") as other:
            c.calibration()
            c.restart()
            other.assert_not_called()
        c.io_pool.submit.assert_not_called()

    def test_home_button_still_calls_home_only(self):
        c = self.ui
        c.ready.set(True)
        c.begin(None)
        c.pool.submit.assert_called_once_with(self.Task.return_value.home_only)

    def test_job_uses_current_ball_and_speeds_for_timing(self):
        c = self.ui
        c.ready.set(True)
        c.begin("tennis")
        log = self.Task.call_args.kwargs["log"]
        self.assertIs(log,c.active_log)
        self.assertEqual(log.folder, app.LOG_DIR)
        self.assertEqual(log.info, ("抓球","网球",8,200.,30.,72.,9.,1.3))
        c.log_error("表格被占用")
        c.tick()
        self.assertIn("日志未保存",c.logs_btn.config.call_args.kwargs["text"])
        self.assertFalse(c.cancel.is_set())
        self.assertFalse(c.failed)

    def test_calibration_uses_matching_entry(self):
        c = self.ui
        c.cam, c.draw, c.controls = Mock(), Mock(), Mock()
        for frozen in (False, True):
            with self.subTest(frozen=frozen), patch.object(app, "FROZEN", frozen), \
                    patch.object(app.os, "startfile") as start, patch.object(app.subprocess, "Popen") as launch:
                c.launch_cal()
                if frozen:
                    start.assert_called_once_with(str(app.HOME / "棋盘格与机械臂标定.exe"))
                    launch.assert_not_called()
                else:
                    entry = app.HOME / "源码" / "一体标定源码" / "integrated_app.py"
                    launch.assert_called_once_with([app.sys.executable, str(entry)])
                    start.assert_not_called()

    def test_logs_button_only_opens_log_folder(self):
        c = self.ui
        with patch.object(app,"LOG_DIR") as folder,patch.object(app.os,"startfile") as opened:
            c.open_logs()
            opened.assert_called_once_with(str(folder))
        c.pool.submit.assert_not_called()

    def test_return_and_pick_share_connection_until_window_closes(self):
        c = self.ui
        for key in (None, "tennis"):
            c.pool.submit.return_value = Future()
            c.ready.set(True)
            c.begin(key)
            self.assertIs(self.Task.call_args.kwargs["connection"], c.connection)
            c.job.set_result("完成")
            c.tick()
            c.connection.close.assert_not_called()
        c.closing = True
        c.tick()
        c.connection.close.assert_called_once()
        c.root.destroy.assert_called_once()

    def test_load_home_below_grip_heights(self):
        frame = dict(current_tool_id=2, current_user_id=1)
        home = dict(frame, actual_position=[55., 60., 40., -160., 20., 0.])
        profiles = {key: SimpleNamespace(**frame, z_mm=75.) for key in app.BALLS}
        vision = Mock()
        vision.session.result = dict(frame, offset_rank=3, max_mm=5., check_mm=5.)
        with patch.object(app, "load_home", return_value=home), \
                patch.object(app, "BallVision", return_value=vision), \
                patch.object(app, "load_profiles", return_value=profiles) as read_profiles:
            self.assertEqual(app.open_data("标定结果", "模型"), (home, vision, profiles))
            read_profiles.assert_called_once_with("标定结果")
            vision.session.check.assert_called_once_with()
            vision.session.result.update(check_mm=5.01)
            with self.assertRaisesRegex(ValueError, "尚未确认"):
                app.open_data("标定结果", "模型")
            vision.session.result.update(error_confirmed=True)
            self.assertEqual(app.open_data("标定结果", "模型"), (home, vision, profiles))

    def test_header_uses_verified_registration_save_time(self):
        c = self.ui
        for name in ("meta", "xyz", "rpy", "cam", "draw"):
            setattr(c, name, Mock())
        home = dict(current_tool_id=2, current_user_id=1, actual_position=[1., 2., 3., 180., 0., 90.])
        session = SimpleNamespace(saved_at="2026-12-25T14:22:37.654321+08:00",
                                  result=dict(max_mm=5., check_mm=1.125))
        vision = SimpleNamespace(session=session)
        profiles = {"tennis": SimpleNamespace(z_mm=74.712, drive_setting=218, angles_deg=(25,12,21))}
        c.loaded((home, vision, profiles))
        text = c.meta.config.call_args.kwargs["text"]
        self.assertIn("2026-12-25 14:22:37", text)
        self.assertIn("1.125 mm", text)
        detail = c.rows["tennis"][0].config.call_args.kwargs["text"]
        self.assertIn("69.712 mm", detail)
        self.assertEqual(profiles["tennis"].z_mm, 74.712)
        self.assertIn("力矩上限 230", detail)
        self.assertEqual(profiles["tennis"].drive_setting, 218)
        self.assertIn("25° / 12° / 21°", detail)

    def test_header_confirmation_and_colour_follow_latest_record(self):
        c = self.ui
        for name in ("meta", "xyz", "rpy", "cam", "draw"):
            setattr(c, name, Mock())
        home = dict(current_tool_id=2, current_user_id=1, actual_position=[1., 2., 3., 180., 0., 90.])
        session = SimpleNamespace(saved_at="2026-12-25T14:22:37+08:00")
        vision = SimpleNamespace(session=session)
        for fit, check in ((5.125, 2.123), (1.563, 6.098)):
            session.result = dict(max_mm=fit, check_mm=check, error_confirmed=True)
            c.loaded((home, vision, {}))
            header = c.meta.config.call_args.kwargs
            self.assertEqual(header["fg"], app.GOLD)
            self.assertIn("超限已确认", header["text"])
            self.assertIn(f"最大拟合误差 {fit:.3f} mm", header["text"])
            self.assertIn(f"右下验证误差 {check:.3f} mm", header["text"])
        session.result = dict(max_mm=4.9, check_mm=5.)
        c.loaded((home, vision, {}))
        header = c.meta.config.call_args.kwargs
        self.assertEqual(header["fg"], app.MUTED)
        self.assertNotIn("超限", header["text"])
        self.assertIn("验证误差 5.000 mm", header["text"])
