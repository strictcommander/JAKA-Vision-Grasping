"""同一棋盘格仅保存最新正式结果和未完成的当前草稿。"""
from datetime import datetime
import json
import os
from pathlib import Path
import re

import cv2 as cv
import numpy as np

from calibration_files import boards, compact, latest_record, writing
from geometry import solve, table_points, validate_poses
from heights import CONTROLLER, load_heights
from plane import SIZE, load_result


NAMES = ("中心", "左上", "右上", "左下", "右下")


def stamp():
    return datetime.now().strftime("%Y%m%d_%H%M%S_%f")


def latest_plane(root):
    folders = boards(root)
    if not folders:
        raise ValueError("未找到台面标定。请先用“台面标定”完成一键标定。")
    return max(folders)


def write_new(path, content):
    # Windows 同目录改名在文件已存在时失败，避免覆盖其它窗口的测量结果。
    path.parent.mkdir(parents=True, exist_ok=True)
    pending = path.with_name(path.name + "." + stamp() + ".tmp")
    with pending.open("xb") as f:
        f.write(content)
        f.flush()
        os.fsync(f.fileno())
    pending.rename(path)


def read_image(path):
    frame = cv.imdecode(np.frombuffer(path.read_bytes(), dtype=np.uint8), cv.IMREAD_COLOR)
    if frame is None or frame.shape != (SIZE[1], SIZE[0], 3):
        raise ValueError("九宫格照片损坏或分辨率不符。")
    return frame


class Session:
    def __init__(self, root, *, verified_only=False):
        self.verified_only = verified_only
        self.saved_at = None
        self.root = Path(root)
        self.source = latest_plane(self.root)
        self.yaml = self.source / "calibration.yaml"
        self.source_bytes = self.yaml.read_bytes()
        self.plane = load_result(self.source)
        self.parent = self.root / "联合标定" / self.source.name
        self.previous = latest_record(self.parent, verified_only=verified_only)
        self.frame = None
        self.result = None
        self.photo = None
        self.pixels = []
        self.poses = [None] * 5
        self.required = self.tool_and_user()
        self.revision = 0
        self.folder = None
        if self.previous:
            self.restore()

    def tool_and_user(self):
        refs = {(r["current_tool_id"], r["current_user_id"]) for r in load_heights(self.root).values()}
        if len(refs) > 1:
            raise ValueError("三球高度的工具或用户坐标系不一致。请先核对。")
        return next(iter(refs), None)

    def check(self):
        if (latest_plane(self.root) != self.source or self.yaml.read_bytes() != self.source_bytes
                or self.tool_and_user() != self.required
                or latest_record(self.parent, verified_only=self.verified_only) != self.previous):
            raise ValueError("标定文件或记录已更新。请点“重新读取”后再操作。")

    def validate(self, poses):
        rows = [p for p in poses if p is not None]
        if rows:
            validate_poses(rows)
        for row in rows:
            if self.required and (row["current_tool_id"], row["current_user_id"]) != self.required:
                t, u = self.required
                raise ValueError(f"与当前球高度不一致。请使用工具 {t}、用户坐标系 {u}。")
            if row["actual_position"][2] != row["z_mm"]:
                raise ValueError("末端 Z 记录不一致。")
            datetime.fromisoformat(row["recorded_at"])

    def table(self, pixels=None):
        px = self.pixels if pixels is None else pixels
        if len(px) > 4:
            raise ValueError("只能标记四个内交点。")
        xy = [self.plane.at(u, v) for u, v in px]
        if any(p is None for p in xy):
            raise ValueError("交点超出了画面。")
        if len(xy) == 4:
            return table_points(xy)
        return [None] + xy + [None] * (4 - len(xy))

    def restore(self):
        self.folder = self.previous.parent
        data = json.loads(self.previous.read_text(encoding="utf-8"))
        if (data["schema_version"] not in (1, 2) or data["calibration"] != self.source.name
                or data["controller_ip"] != CONTROLLER[0] or data["names"] != list(NAMES)
                or len(data["poses"]) != 5 or data["H_pixel_to_board"] != self.plane.h.tolist()):
            raise ValueError("联合记录和台面标定不一致，请核对原始文件。")
        self.poses = data["poses"]
        self.validate(self.poses)
        self.revision = data["revision"]
        self.saved_at = data["saved_at"]
        self.photo, self.pixels = data["photo"], data["corners_px"]
        if self.photo:
            if not re.fullmatch(r"grid_\d{6}\.png", self.photo):
                raise ValueError("照片文件名不符。")
            self.frame = read_image(self.folder / self.photo)
        elif self.pixels:
            raise ValueError("缺少交点对应的原图。")
        points = self.table()
        if self.previous.name == "result.json":
            saved = data["transform"]
            confirmed = data["status"] == "confirmed_over_limit"
            if (data["status"] not in ("verified", "confirmed_over_limit")
                    or saved.get("error_confirmed", False) is not confirmed):
                raise ValueError("联合标定的超限确认记录不一致。")
            approved = (saved["max_mm"], saved["check_mm"]) if confirmed else None
            self.result = solve(points, self.poses, legacy=data["schema_version"] == 1,
                                confirmed_errors=approved)
            if (not np.allclose(points, data["table_mm"])
                    or not np.allclose(self.result["matrix_mm"], saved["matrix_mm"])):
                raise ValueError("复算与原联合标定结果不一致。")
            if data["schema_version"] == 2:
                for key in ("model", "offset_rank", "tcp_to_center_tool_mm", "corrections_mm",
                            "reference_positions_mm", "reference_pose"):
                    value = self.result[key]
                    if isinstance(value, list):
                        ok = np.shape(saved[key]) == np.shape(value) and np.allclose(
                            saved[key], value, atol=1e-7, rtol=1e-9)
                    else:
                        ok = saved[key] == value
                    if not ok:
                        raise ValueError("三指中心补偿与原始点位不一致。")
        elif data["status"] != "draft":
            raise ValueError("草稿格式错误。")

    @property
    def ready(self):
        return len(self.pixels) == 4 and all(self.poses) and self.result is None

    def commit(self, **changes):
        if self.verified_only:
            raise ValueError("抓球程序仅可读取联合标定。")
        with writing(self.root):
            self._commit(**changes)
            compact(self.root)

    def _commit(self, *, pixels=None, poses=None, frame=None, final=False, new=False,
                confirmed_errors=None):
        self.check()
        if self.result is not None and not new:
            raise ValueError("标定已完成。请点“重新对点”。")
        folder = self.parent / stamp() if new or self.folder is None else self.folder
        if new and self.folder and folder <= self.folder:
            raise ValueError("新标定时间未晚于现有结果，请核对电脑时间。")
        rev = 1 if new else self.revision + 1
        if new:
            pixels, poses = [], [None] * 5
        photo = None if new else self.photo
        if frame is not None:
            if frame.shape != (SIZE[1], SIZE[0], 3) or frame.dtype != np.uint8:
                raise ValueError("请使用 1280 × 720 原始相机画面。")
            photo, pixels = f"grid_{rev:06d}.png", []
        px = self.pixels if pixels is None else pixels
        rows = self.poses if poses is None else poses
        if len(rows) != 5 or (px and not photo):
            raise ValueError("点位记录不完整。")
        self.validate(rows)
        points = self.table(px)
        if final and (any(p is None for p in points) or not all(rows)):
            raise ValueError("请完成四个交点和五个机械臂位置的记录。")
        result = solve(points, rows, confirmed_errors=confirmed_errors) if final else None
        status = "draft"
        if final:
            status = "confirmed_over_limit" if result.get("error_confirmed") else "verified"
        record = dict(schema_version=2, revision=rev, status=status,
                      calibration=self.source.name, H_pixel_to_board=self.plane.h.tolist(),
                      controller_ip=CONTROLLER[0], plane_unit="m", xy_unit="mm", angle_unit="deg",
                      saved_at=datetime.now().astimezone().isoformat(), names=list(NAMES),
                      photo=photo, corners_px=px, table_mm=points, poses=rows,
                      fit_indices=[0, 1, 2, 3], check_index=4, transform=result)
        payload = (json.dumps(record, allow_nan=False, ensure_ascii=False, indent=2) + "\n").encode()
        target = folder / ("result.json" if final else f"draft_{rev:06d}.json")
        if frame is not None:
            ok, encoded = cv.imencode(".png", frame)
            if not ok:
                raise OSError("照片编码失败。")
            write_new(folder / photo, encoded.tobytes())
        write_new(target, payload)
        self.saved_at = record["saved_at"]
        if frame is not None or new:
            self.frame = frame
        self.previous, self.revision, self.folder = target, rev, folder
        self.pixels, self.photo, self.poses, self.result = px, photo, rows, result

    def record(self, index, pose):
        rows = self.poses.copy()
        rows[index] = pose
        self.commit(poses=rows)

    def project(self, u, v):
        xy = self.plane.at(u, v)
        if xy is None or not self.result:
            return xy, None
        robot = np.asarray(self.result["matrix_mm"]) @ [*xy, 1.0]
        return xy, robot[:2]
