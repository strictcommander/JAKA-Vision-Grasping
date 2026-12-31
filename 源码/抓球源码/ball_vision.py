"""按球心高度修正视差，得到球心正下方的台面坐标和参考姿态下的工具点。

检测框和十字保留在原图位置。格号、稳定性和抓取共用修正后的坐标。
稳定只描述连续检测的一致性，不能作为允许机械臂下降的依据。
"""

from ast import literal_eval
from collections import deque
from contextlib import closing
from dataclasses import dataclass
from itertools import combinations
from math import dist, isfinite
from time import monotonic

import cv2 as cv
import numpy as np

from acquire import camera_frames
from geometry import GRID_TOLERANCE_MM
from heights import BALLS
from plane import SIZE
from registration import Session
from vision import CONFIDENCE, Detector


CLASSES = ("tennis", "pingpong", "baseball")
# 默认光心距台面 530 毫米，光心正下方对应画面中心。
CAMERA_HEIGHT_MM = 530.0
DIAMETER = {"baseball": 70, "tennis": 60, "pingpong": 40}
MIN_FRAMES = 5
MIN_SPAN_S = 0.30
MAX_GAP_S = 0.50
WINDOW_S = 0.80
MAX_DRIFT_MM = 3.0


def check_camera_height(mm):
    # 俯拍时光心必须高于最高的球顶。高度和偏移均以毫米为单位。
    if type(mm) not in (int, float) or not isfinite(mm) or round(mm, 1) != mm:
        raise ValueError("摄像头高度需填毫米数，最多一位小数。")
    if mm <= max(DIAMETER.values()):
        raise ValueError(f"摄像头高度须大于 {max(DIAMETER.values())} mm。")
    return float(mm)


@dataclass(frozen=True)
class Ball:
    pixel: tuple
    box: tuple
    table_xy: tuple
    arm_xy: tuple
    confidence: float
    stable: bool
    inside: bool  # 是否落在整张九宫格内。
    cell: int | None = None  # 从左上起按行编号 1 至 9。


def needs_clearance(target, other):
    """格内只看同格和周围八格。格外球没有格号，按实测位置检查。"""
    if not other.inside or target.cell is None or other.cell is None:
        return True
    row, col = divmod(target.cell - 1, 3)
    r, c = divmod(other.cell - 1, 3)
    return abs(row - r) <= 1 and abs(col - c) <= 1


@dataclass(frozen=True)
class Scene:
    at: float
    frame: np.ndarray
    balls: dict
    issues: tuple
    locked: bool = False
    grid_issues: tuple | None = None
    # 单抓只关心所选球自身是否重框或截边。全场问题仍供自动抓取和回位使用。
    target_issues: dict[str,str] | None = None


def _verify_model(net):
    meta = net.get_modelmeta().custom_metadata_map
    if (meta.get("task") != "detect" or
            literal_eval(meta.get("names", "{}")) != dict(enumerate(CLASSES)) or
            literal_eval(meta.get("args", "{}")).get("nms") is not True):
        raise ValueError("三球模型的类别顺序或检测设置与台面标定程序不一致。")


def grid_geometry(table):
    corners = np.asarray(table, dtype=float)[1:]
    tl, tr, bl, br = corners
    center = corners.mean(axis=0)
    right = ((tr - tl) + (br - bl)) / 2
    down = ((bl - tl) + (br - tr)) / 2
    basis = np.column_stack((right, down))
    if not np.isfinite(basis).all() or np.linalg.matrix_rank(basis) != 2:
        raise ValueError("九宫格内交点不能确定行列方向。")
    origin = center - 1.5 * (right + down)
    to_cell = np.linalg.inv(basis)
    rows, cols = np.indices((4, 4))
    grid_mm = origin + cols[..., None] * right + rows[..., None] * down
    residual = grid_mm[1:3, 1:3].reshape(4, 2) - corners
    if np.linalg.norm(residual, axis=1).max() > GRID_TOLERANCE_MM:
        raise ValueError("内交点与等间距九宫格不一致，请复核四个交点。")
    return origin, to_cell, grid_mm


class BallVision:
    def __init__(self, results_dir, model_path):
        self.session = Session(results_dir, verified_only=True)
        if not self.session.result or self.session.result.get("model") != "three_finger_center":
            raise ValueError("最新一组尚无通过验证的三指中心标定，请先完成机械臂对点。")
        self._build_grid()
        self._camera_xy = self._project((SIZE[0] / 2, SIZE[1] / 2), "画面中心")
        self.detector = Detector(model_path)
        _verify_model(self.detector.net)
        self._history = {name: deque() for name in CLASSES}
        self.camera_height_mm = CAMERA_HEIGHT_MM

    def set_camera_height(self, mm):
        """仅在识别线程的两帧之间更新，旧坐标不能参与新一轮稳定性判断。"""
        self.camera_height_mm = check_camera_height(mm)
        for rows in self._history.values():
            rows.clear()

    def _build_grid(self):
        # 内角点在整张九宫格中的列、行坐标分别为 1 或 2。桌面已经过单应变换，
        # 因此在毫米平面上按列、行等间隔做仿射最小二乘拟合，保留纸张两向实测节距。
        self._origin, self._to_cell, self.grid_mm = grid_geometry(self.session.table())
        # 棋盘格定义的原始矩阵目标单位为米。整张纸可超过棋盘边界，不能据此裁切。
        xy1 = np.concatenate((self.grid_mm / 1000, np.ones((4, 4, 1))), axis=2)
        uvw = xy1 @ np.linalg.inv(self.session.plane.h).T
        w = uvw[..., 2:]
        if not np.isfinite(uvw).all() or not (np.all(w > 0) or np.all(w < 0)):
            raise ValueError("九宫格外框无法投影回相机画面。")
        self.grid_px = uvw[..., :2] / w
        ring = ([0, 0, 3, 3], [0, 3, 3, 0])
        self.outer_mm = self.grid_mm[ring]
        self.outer_px = self.grid_px[ring]
        self.inner_px = self.grid_px[[[0, 3], [0, 3], [1, 1], [2, 2]],
                                     [[1, 1], [2, 2], [0, 3], [0, 3]]]

    def cell_at(self, x, y):
        """由桌面毫米坐标取格号。内分界线归右侧、下侧，外边线包含在九宫格内。"""
        cr = self._to_cell @ (np.array([x, y], dtype=float) - self._origin)
        if not np.isfinite(cr).all():
            raise ValueError("桌面坐标无效。")
        # 仅消除矩阵往返运算在整数边界上的浮点舍入误差。
        nearest = np.rint(cr)
        col, row = np.where(abs(cr - nearest) <= 64 * np.finfo(float).eps, nearest, cr)
        if not (0 <= col <= 3 and 0 <= row <= 3):
            return None
        return 1 + min(int(col), 2) + 3 * min(int(row), 2)

    def cell_at_pixel(self, u, v):
        """查询台面本身的格号，球心须先按高度修正再判格。"""
        xy = self.session.plane.at(u, v)
        return None if xy is None else self.cell_at(*xy)

    def _project(self, pixel, label):
        xy, arm = self.session.project(*pixel)
        if xy is None or arm is None or not np.isfinite([xy, arm]).all():
            raise ValueError(f"{label}坐标无法投影，请检查联合标定。")
        return np.array([xy, arm], dtype=float)

    def _ball_xy(self, name, pixel):
        # 先把视线投到台面，再按相似三角形向相机正下方收回半径与相机高度之比。
        # 台面到机械臂是仿射变换，两套毫米坐标可使用同一比例，不能直接缩放像素。
        projected = self._project(pixel, BALLS[name])
        ratio = (DIAMETER[name] / 2) / self.camera_height_mm
        return projected + (self._camera_xy - projected) * ratio

    def _stable(self, name, at, xy):
        rows = self._history[name]
        if rows and (at <= rows[-1][0] or at - rows[-1][0] > MAX_GAP_S):
            rows.clear()
        rows.append((at, xy))
        while at - rows[0][0] > WINDOW_S:
            rows.popleft()
        # 不平均、不删除离群点，检查整个窗口内的漂移，仍使用当前帧修正后的坐标。
        return (len(rows) >= MIN_FRAMES and at - rows[0][0] >= MIN_SPAN_S and
                all(dist(a[1], b[1]) <= MAX_DRIFT_MM for a, b in combinations(rows, 2)))

    def process(self, frame, *, at=None):
        """处理一帧原始 BGR 图片，at 是采集时的单调时钟，供离线回放使用。"""
        if at is None:
            at = monotonic()
        if not isfinite(at):
            raise ValueError("相机时间无效。")
        if frame.shape != (SIZE[1], SIZE[0], 3) or frame.dtype != np.uint8:
            raise ValueError("FF-Camera 需要提供 1280 × 720 的 8 位彩色画面。")
        boxes = self.detector.predict(frame)
        if boxes.ndim != 2 or boxes.shape[1] != 6 or not np.isfinite(boxes).all():
            raise ValueError("三球模型输出格式或数值无效。")
        groups = {name: [] for name in CLASSES}
        for raw in boxes:
            x1, y1, x2, y2, score, cls = map(float, raw)
            if (not cls.is_integer() or not 0 <= cls < len(CLASSES) or not CONFIDENCE < score <= 1
                    or not 0 <= x1 < x2 <= SIZE[0] or not 0 <= y1 < y2 <= SIZE[1]):
                raise ValueError("三球模型输出类别、置信度或边界不正确。")
            groups[CLASSES[int(cls)]].append(((x1, y1, x2, y2), score))
        balls, issues, occupied = {}, [], {}
        grid_issues = []
        target_issues = {}
        def ambiguous(name, message, candidates):
            target_issues[name] = message
            # 自动复查只排除框完全在九宫格外的残影或截边球。
            issues.append(message)
            for (left,top,right,bottom), _ in candidates:
                rect = np.float32(((left,top),(right,top),(right,bottom),(left,bottom)))
                area, _ = cv.intersectConvexConvex(self.outer_px.astype(np.float32),rect)
                # 框完全在格外时，球心正下方仍可能在格内，不能据此判空。
                pixel = ((left + right) / 2, (top + bottom) / 2)
                if area != 0 or self.cell_at(*self._ball_xy(name, pixel)[0]) is not None:
                    grid_issues.append(message)
                    break
        for name, candidates in groups.items():
            if len(candidates) != 1:
                self._history[name].clear()
                if candidates:
                    ambiguous(name, f"检测到多个{BALLS[name]}，无法确定目标。",candidates)
                continue
            box, score = candidates[0]
            x1, y1, x2, y2 = box
            if x1 == 0 or y1 == 0 or x2 == SIZE[0] or y2 == SIZE[1]:
                self._history[name].clear()
                ambiguous(name, f"{BALLS[name]}碰到画面边缘，无法确认球心。",candidates)
                continue
            pixel = ((x1+x2)/2, (y1+y2)/2)
            xy, arm = self._ball_xy(name, pixel)
            xy = tuple(map(float, xy))
            cell = self.cell_at(*xy)
            if cell is not None:
                if cell in occupied:
                    issues.append(f"{BALLS[occupied[cell]]}和{BALLS[name]}同时位于第 {cell} 格，请检查。")
                    grid_issues.append(issues[-1])
                occupied[cell] = name
            balls[name] = Ball(pixel, box, xy, tuple(map(float, arm)), score,
                               self._stable(name, at, xy), cell is not None, cell)
        marked = self.detector.overlay(frame, boxes)
        for ball in balls.values():
            center = tuple(round(v) for v in ball.pixel)
            cv.drawMarker(marked, center, (28, 28, 28), cv.MARKER_CROSS, 21, 4, cv.LINE_AA)
            cv.drawMarker(marked, center, (255, 255, 255), cv.MARKER_CROSS, 21, 2, cv.LINE_AA)
        return Scene(at, marked, balls, tuple(issues), grid_issues=tuple(grid_issues),
                     target_issues=target_issues)

    def frames(self, fixed_positions=None):
        """移向球后只送原始预览和锁定坐标，下一轮识别重新积累稳定记录。"""
        for rows in self._history.values():
            rows.clear()
        with closing(camera_frames()) as frames:
            for frame in frames:
                locked = fixed_positions() if fixed_positions is not None else None
                if locked is None:
                    yield self.process(frame)
                else:
                    for rows in self._history.values():
                        rows.clear()
                    yield Scene(monotonic(), frame, locked, (), locked=True)
