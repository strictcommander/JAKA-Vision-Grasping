"""联合标定 Qt 视图。相机、坐标映射、五点记录与验收使用原始控制器。"""
from concurrent.futures import ThreadPoolExecutor
from datetime import datetime
import sys
from threading import Event
import numpy as np
import cal_ui as ui
import integrated_app as integrated
import joint_app as joint
from quality import assess
from report_view import _over
from grid_crossings import GridError, detect_grid


class Board(integrated.IntegratedApp):
    def __init__(self, root, directory):
        ui.use_qt(integrated, joint)
        self.root, self.directory = root, directory
        root.controller = self
        self.page = self.wait_page = self.image_bounds = None
        self.board = self.board_path = self.saved_image = None
        self.preview = self.packet = self.calculation = None
        self.stop_preview = Event()
        self.pool = ThreadPoolExecutor(max_workers=1)
        self.work = self.session = self.photo = self.viewport = self.focus = None
        self.scale = 1
        self.review = {}
        self.pages = [ui.Field(visible=False) for _ in range(3)]
        self.tabs = []
        for i, title in enumerate(("棋盘格标定", "机械臂对点", "误差复核")):
            self.tabs.append(root.field(f"tab{i}", title))
            root.actions[f"tab{i}"] = lambda k=i: self.switch(k)
        for key, text, fn in (
            ("open_btn", "打开记录", self.open_folder), ("new_btn", "重新对点", self.new),
            ("reload_btn", "重新读取", self.reload), ("cal_btn", "一键标定", self.calibrate_board),
            ("live_btn", "打开实时预览", self.toggle_preview), ("next_btn", "机械臂对点", lambda: self.switch(1)),
            ("check_grid", "显示标定点", lambda: self.overlay.set(not self.overlay.get())),
            ("shot", "拍摄九宫格", self.capture), ("undo", "撤回选点", self.undo_mark),
            ("auto_points", "自动选点", self.recognize),
            ("solve_btn", "计算并保存", self.calculate),
        ):
            setattr(self, key, root.field(key, text))
            root.actions[key] = fn
        for key in ("board_state", "board_details", "board_message", "source_name", "readout",
                    "hint", "detail", "title", "progress", "meta", "guide", "xy"):
            setattr(self, key, root.field(key))
        self.overlay = ui.Field()
        self.overlay.set(True)
        self.rows = []
        for i in range(5):
            self.rows.append((root.field(f"record{i}"), root.field(f"value{i}")))
            root.actions[f"record{i}"] = lambda k=i: self.start(k)
        self.screen = root.canvases["boardImage"] = ui.Canvas(self.render_board)
        self.canvas = root.canvases["pointImage"] = ui.Canvas(self.draw)
        self.reload()
        self.switch(2 if self.session and self.session.result else 1 if self.session else 0)

    def refresh(self):
        super().refresh()
        s = self.session
        available = bool(s and s.photo and not s.result and not s.pixels and not self.work)
        self.auto_points.config(state="normal" if available else "disabled")
        if s and not s.photo:
            self.guide.config(text="移开遮挡物后拍摄九宫格，自动识别四个内交点。请关闭占用相机的“台面标定”。")

    def finish(self, index):
        # 只对刚拍摄且已成功保存的照片触发一次，重读、撤回和手动补点均不触发。
        previous = self.session.photo
        super().finish(index)
        if index is None and self.work is None and self.session.photo != previous:
            self.recognize()

    def recognize(self):
        s = self.session
        if self.work or self.page != 1 or not s or s.result or s.pixels or s.frame is None:
            return
        self.work = self.pool.submit(detect_grid, s.frame, s.plane)
        self.refresh()
        self.guide.config(text="正在识别四个内交点…")
        self.notice("正在定位九宫格内交点…", joint.BLUE)
        self.root.after(30, self.finish_recognition)

    def finish_recognition(self):
        if not self.work.done():
            self.root.after(30, self.finish_recognition)
            return
        task, self.work = self.work, None
        try:
            pixels = task.result()
            self.session.commit(pixels=pixels)
        except GridError as exc:
            self.refresh()
            self.notice(f"{exc} 可手动选点或重拍。", integrated.AMBER)
        except Exception as exc:
            self.refresh()
            self.notice(f"自动选点失败，{exc}", joint.RED)
        else:
            self.refresh()
            self.guide.config(text="已自动标出四个内交点。可撤回选点，再点击原图修正。")

    def font(self, size, strong=False):
        return size, strong

    def render_board(self):
        if self.preview and self.packet is None:
            # 连接提示由画面中央的玻璃标签绘制，旧画面不再接收坐标查询。
            self.screen.delete("all")
            self.image_bounds = None
            self.source_name.config(text="实时画面    FF-Camera")
            return
        super().render_board()

    def pointer(self, name, kind, event):
        if self.page == 0 and name == "boardImage":
            if kind == "leave":
                self.prompt()
            elif kind == "move":
                self.mouse(event)
        elif self.page == 1 and name == "pointImage":
            if kind == "click":
                self.mark(event)
            elif kind == "leave":
                self.clear_cursor()
            elif kind == "move":
                self.move(event)

    def view_state(self):
        return dict(page=self.page, grid=self.overlay.get(), review=self.review, saved=bool(self.board),
                    zLimit=f"{joint.Z_SPAN_MM:g}", camera=bool(self.preview), clickable=bool(self.canvas.cursor),
                    waiting=bool(self.preview and self.packet is None),
                    stamp=integrated.display_time(self.board_path) if self.board else "",
                    points=f"{integrated.COLS} × {integrated.ROWS}", pitch=f"{integrated.CELL_MM:g} mm",
                    rms=f"{self.board.rms:.3f} mm" if self.board else "—",
                    peak=f"{self.board.peak:.3f} mm" if self.board else "—")

    def report(self):
        session = self.session
        if not session or not session.result:
            self.review = dict(ready=False, title="等待机械臂对点", text="请先记录五个位置并完成计算，再查看误差。")
            return
        try:
            session.check()
            saved = datetime.fromisoformat(session.saved_at).strftime("%Y-%m-%d   %H:%M:%S")
            review = assess(session)
            points = np.asarray(session.table())
        except Exception as exc:
            self.review = dict(ready=False, title="复核未完成", text=str(exc))
            return
        r = session.result
        confirmed = r.get("error_confirmed") is True
        held, check = review["held_out_mm"], review["check_mm"]
        warned = _over(max(held[:4]))
        if confirmed:
            verdict = f"联合标定误差超过 {joint.ERROR_MM:g} mm，已人工确认保存。"
        elif warned:
            verdict = "正式标定已通过，部分点的留出误差超过参考值。"
        else:
            verdict = "当前标定的拟合误差和五点留出误差均在限值内。"
        predicted = (np.asarray(r["matrix_mm"]) @ [*points[4], 1.])[:2]
        measured = np.asarray(r["reference_positions_mm"][4][:2])
        width, height = np.ptp(points, axis=0)
        metrics = [dict(name=name, value=f"{v:.3f}", over=bool(i and _over(v))) for i, (name, v) in enumerate((
            ("棋盘格均方根误差", session.plane.rms), ("联合拟合均方根误差", r["rms_mm"]),
            ("拟合最大误差", r["max_mm"]), ("右下点验证误差", check)))]
        rows = [dict(name=name, xy="%.2f  /  %.2f" % tuple(point), error=f"{err:.3f}",
                     held=f"{other:.3f}", high=bool(_over(err)), warning=bool(_over(other)))
                for name, point, err, other in zip(joint.NAMES, points, r["errors_mm"], held)]
        coords = [dict(name=name, text=f"{v[0]:.3f}  /  {v[1]:.3f}") for name, v in (
            ("预测 X / Y", predicted), ("实测 X / Y", measured), ("预测减实测", predicted-measured))]
        self.review = dict(ready=True, title="联合标定超限，已人工确认" if confirmed else "联合标定通过",
                           saved=saved, confirmed=confirmed, warning=bool(confirmed or warned),
                           verdict=verdict, limit=f"{joint.ERROR_MM:.1f}", metrics=metrics, rows=rows,
                           coords=coords, reference=f"工具 {r['current_tool_id']}  ·  用户坐标系 {r['current_user_id']}",
                           scope=f"对点范围约 {width:.0f} × {height:.0f} mm    ·    三指中心高度差 {r['z_span_mm']:.3f} mm"
                                 "    ·    以中心点手腕姿态为准，尚未验证实际抓球精度")


def main():
    integrated.cv.setNumThreads(2)
    app = ui.application("棋盘格与机械臂标定", "board")
    desk = ui.Desk()
    Board(desk, ui.HOME / "标定结果")
    engine = ui.open_window(app, desk, "Board.qml")
    result = app.exec()
    engine.deleteLater()
    return result


if __name__ == "__main__":
    sys.exit(main())
