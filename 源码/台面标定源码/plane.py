"""台面单应标定。计算使用原始图像像素和米，界面使用毫米。"""

from dataclasses import dataclass
from datetime import datetime
from pathlib import Path
from tempfile import TemporaryDirectory

from calibration_files import boards, compact, writing

import cv2 as cv
import numpy as np

COLS, ROWS, CELL_MM = 9, 6, 25
BOARD_MM = ((COLS - 1) * CELL_MM, (ROWS - 1) * CELL_MM)
SIZE = (1280, 720)
SPEC = {
    "schema_version": 1, "image_width": SIZE[0], "image_height": SIZE[1],
    "camera_frame": "ff_camera_optical_frame", "board_frame": "table_frame",
    "cols": COLS, "rows": ROWS, "square_size_m": CELL_MM / 1000.0, "use_camera_info": 0,
}


class BoardError(ValueError):
    """当前帧不能用于台面标定。"""


@dataclass
class Plane:
    h: np.ndarray
    points: np.ndarray
    origin: int
    rms: float
    peak: float

    def at(self, u, v):
        """原始像素投到固定台面，允许查询原棋盘覆盖范围以外的台面纸。"""
        if not (0 <= u < SIZE[0] and 0 <= v < SIZE[1]):
            return None
        pos = self.h @ (u, v, 1.0)
        if not np.isfinite(pos).all() or abs(pos[2]) < 1e-12:
            return None
        x, y = pos[:2] * (1000.0 / pos[2])
        return x, y

    @staticmethod
    def inside(x, y):
        return 0 <= x <= BOARD_MM[0] and 0 <= y <= BOARD_MM[1]


def fit(corners):
    grid = np.asarray(corners, dtype=np.float64).reshape(ROWS, COLS, 2)
    if not np.isfinite(grid).all():
        raise BoardError("棋盘角点数值无效。")
    # 按画面方向定义原点，不依赖 OpenCV 从哪一个角开始编号。
    dx = np.diff(grid, axis=1)
    dy = np.diff(grid, axis=0)
    if not (np.all(abs(dx[:, :, 0]) > abs(dx[:, :, 1])) and
            np.all(abs(dy[:, :, 1]) > abs(dy[:, :, 0]))):
        raise BoardError("请横放棋盘格，使长边朝左右方向。")
    xsign = np.sign(dx[0, 0, 0])
    ysign = np.sign(dy[0, 0, 1])
    if not (np.all(dx[:, :, 0] * xsign > 0) and np.all(dy[:, :, 1] * ysign > 0)):
        raise BoardError("棋盘角点排列不完整，请检查遮挡。")
    origin = int(xsign < 0) + 2 * int(ysign > 0)
    if origin & 1:
        grid = grid[:, ::-1]
    if origin & 2:
        grid = grid[::-1]
    pixels = np.ascontiguousarray(grid.reshape(-1, 2))
    target = np.mgrid[:COLS, :ROWS].T.reshape(-1, 2) * (CELL_MM / 1000.0)
    # 与课程 table_calibration 一致，全体 54 点参与拟合，不剔除偏差较大的点。
    h, _ = cv.findHomography(pixels, target, method=0)
    if h is None or not np.isfinite(h).all() or np.linalg.matrix_rank(h) != 3:
        raise BoardError("无法确定台面坐标，请检查棋盘是否平整。")
    projected = cv.perspectiveTransform(pixels[:, None, :], h).reshape(-1, 2)
    errors = np.linalg.norm(projected - target, axis=1) * 1000
    rms, peak = float(np.sqrt(np.mean(errors ** 2))), float(errors.max())
    if not np.isfinite(errors).all() or rms > 2.0 or peak > 4.0:
        raise BoardError(f"误差超出课程限值。均方根 {rms:.2f} mm，最大 {peak:.2f} mm。")
    return Plane(h, grid.copy(), origin, rms, peak)


def calibrate(frame):
    if frame.shape != (SIZE[1], SIZE[0], 3):
        raise BoardError("相机分辨率与 1280 × 720 不符。")
    gray = cv.cvtColor(frame, cv.COLOR_BGR2GRAY)
    ok, corners = cv.findChessboardCornersSB(
        gray, (COLS, ROWS), flags=cv.CALIB_CB_NORMALIZE_IMAGE | cv.CALIB_CB_ACCURACY)
    if not ok or corners is None or corners.size != ROWS * COLS * 2:
        raise BoardError("未找到全部 54 个内角点。请完整露出棋盘格，再试一次。")
    return fit(corners)


def draw_grid(bgr, plane):
    points = np.rint(plane.points).astype(int)
    for x, y in points.reshape(-1, 2):
        cv.circle(bgr, (x, y), 6, (54, 40, 15), -1, cv.LINE_AA)
        cv.circle(bgr, (x, y), 4, (212, 247, 34), -1, cv.LINE_AA)
    o = tuple(points[0, 0])
    for end, text, offset, color in (
        (points[0, 2], "X", (0, 33), (45, 59, 230)),
        (points[2, 0], "Y", (-33, 8), (63, 153, 0)),
    ):
        for ink, width in (((255, 255, 255), 8), (color, 4)):
            cv.arrowedLine(bgr, o, tuple(end), ink, width, cv.LINE_AA, tipLength=0.16)
            cv.putText(bgr, text, tuple(end + offset), cv.FONT_HERSHEY_SIMPLEX,
                       0.83, ink, width - 1, cv.LINE_AA)
    cv.circle(bgr, o, 10, (255, 255, 255), -1, cv.LINE_AA)
    cv.circle(bgr, o, 7, (172, 56, 30), -1, cv.LINE_AA)
    for color, width in (((255, 255, 255), 7), ((140, 51, 15), 3)):
        cv.putText(bgr, "O", (o[0] - 30, o[1] + 28), cv.FONT_HERSHEY_SIMPLEX,
                   0.8, color, width, cv.LINE_AA)


def save_result(parent, frame, plane):
    """新标定写入并复核成功后整体发布，覆盖旧棋盘格及其联合标定。"""
    mode = cv.FileStorage_WRITE | cv.FileStorage_MEMORY | cv.FileStorage_FORMAT_YAML_1_0
    storage = cv.FileStorage("calibration.yaml", mode)
    for key, value in {
        **SPEC, "origin_corner": plane.origin, "H_pixel_to_board": plane.h,
        "points_from_bottom_left_px": plane.points.reshape(-1, 2),
        "rms_error_mm": plane.rms, "max_error_mm": plane.peak,
    }.items():
        storage.write(key, value)
    yaml = storage.releaseAndGetString()
    image = frame.copy()
    draw_grid(image, plane)
    ok, encoded = cv.imencode(".png", image)
    if not ok:
        raise OSError("无法生成标定图。")
    parent = Path(parent)
    with writing(parent):
        folder = parent / datetime.now().strftime("%Y%m%d_%H%M%S_%f")
        previous = boards(parent)
        if previous and folder <= max(previous):
            raise BoardError("新标定时间未晚于现有结果，请核对电脑时间。")
        with TemporaryDirectory(dir=parent, prefix=".board-") as tmp:
            staging = Path(tmp)
            (staging / "board_calibrated.png").write_bytes(encoded.tobytes())
            (staging / "calibration.yaml").write_text(yaml, encoding="utf-8", newline="\n")
            load_result(staging)
            staging.rename(folder)
        compact(parent)
    return folder


def load_result(folder):
    """只加载指定结果，不在相机断开或数据无效时切换其他标定。"""
    data = (Path(folder) / "calibration.yaml").read_text(encoding="utf-8")
    fs = cv.FileStorage(data, cv.FileStorage_READ | cv.FileStorage_MEMORY)
    try:
        for key, expected in SPEC.items():
            node = fs.getNode(key)
            actual = node.string() if isinstance(expected, str) else node.real()
            if node.empty() or actual != expected:
                raise BoardError("保存的采集规格或棋盘规格与当前不符。")
        h = fs.getNode("H_pixel_to_board").mat()
        pts = fs.getNode("points_from_bottom_left_px").mat()
        origin = fs.getNode("origin_corner").real()
        rms = fs.getNode("rms_error_mm").real()
        peak = fs.getNode("max_error_mm").real()
    finally:
        fs.release()
    if (origin not in (0, 1, 2, 3) or h is None or h.shape != (3, 3)
            or pts is None or pts.shape != (COLS * ROWS, 2)
            or np.any(pts < 0) or np.any(pts >= SIZE)):
        raise BoardError("保存的标定数据不完整。")
    check = fit(pts)
    if (check.origin != 0 or not np.allclose(check.h, h, rtol=1e-8, atol=1e-12)
            or not np.allclose([check.rms, check.peak], [rms, peak], atol=1e-6)):
        raise BoardError("保存的矩阵、误差与角点记录不一致。")
    return Plane(h, check.points, int(origin), rms, peak)
