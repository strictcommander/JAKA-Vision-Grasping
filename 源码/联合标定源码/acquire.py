"""只在用户点击时接收机械臂状态或采集 FF-Camera 原始画面。"""

from contextlib import closing
from math import dist
from time import sleep

import cv2 as cv
import numpy as np

from geometry import orientation_difference_deg
from heights import read_pose
from plane import SIZE


def read_still_pose():
    """对比三次实际反馈，全部稳定后原样返回最后一条。"""
    samples = [read_pose()]
    for _ in range(2):
        sleep(0.175)
        current = read_pose()
        # 逐对比较，保证首尾慢漂及中间短暂移动都能被发现。
        for previous in samples:
            if any(current[k] != previous[k] for k in ("current_tool_id", "current_user_id")):
                raise ValueError("采样时工具或用户坐标系发生变化，请核对后重新记录。")
            a, b = previous["actual_position"], current["actual_position"]
            if (dist(a[:3], b[:3]) > 0.5 + 1e-9
                    or orientation_difference_deg(a[3:], b[3:]) > 0.5 + 1e-9):
                raise ValueError("采样时末端位置变化超过 0.5 mm 或姿态变化超过 0.5°，请停稳后重新记录。")
        samples.append(current)
    return samples[-1]


def camera_frames():
    """仅以原始标定分辨率取帧，由调用方关闭生成器以释放相机。"""
    hint = "请关闭占用相机的“台面标定”程序，确认 FF-Camera 已连接后重拍。"
    try:
        devices = [d for d in cv.videoio_registry.enumerateDevices()
                   if d.backend == cv.CAP_DSHOW and d.cam_name == "FF-Camera"]
        if len(devices) != 1:
            raise RuntimeError(f"检测到 {len(devices)} 台 FF-Camera，只能连接一台。{hint}")
        stream = cv.VideoCapture(devices[0].cam_idx, cv.CAP_DSHOW)
        try:
            if not stream.isOpened():
                raise RuntimeError("无法打开 FF-Camera。" + hint)
            stream.set(cv.CAP_PROP_FRAME_WIDTH, SIZE[0])
            stream.set(cv.CAP_PROP_FRAME_HEIGHT, SIZE[1])
            while True:
                ok, frame = stream.read()
                if not ok or frame is None:
                    raise RuntimeError("未收到相机画面。" + hint)
                if frame.shape != (SIZE[1], SIZE[0], 3) or frame.dtype != np.uint8:
                    raise RuntimeError(f"FF-Camera 需要提供 {SIZE[0]} × {SIZE[1]} 的 8 位彩色画面。{hint}")
                yield frame
        finally:
            stream.release()
    except cv.error as exc:
        raise RuntimeError("FF-Camera 拍摄失败。" + hint) from exc


def capture_table():
    """拍完一张后立即释放相机。"""
    with closing(camera_frames()) as frames:
        return next(frames)
