"""固定取流规格，原图供标定，检测框只画到显示副本上。"""

from pathlib import Path
import os

import cv2 as cv
import numpy as np
import onnxruntime as ort
from PIL import Image, ImageDraw, ImageFont

from plane import SIZE

# 导出模型、实时检测和界面显示共用这个置信度阈值。
CONFIDENCE = 0.70
LABELS = [("网球", "#00674F"), ("乒乓球", "#A93A08"), ("棒球", "#154BA8")]


def camera():
    devices = [d for d in cv.videoio_registry.enumerateDevices()
               if d.backend == cv.CAP_DSHOW and d.cam_name == "FF-Camera"]
    if len(devices) != 1:
        raise RuntimeError(f"找到 {len(devices)} 台 FF-Camera。请接入一台外接相机。")
    stream = cv.VideoCapture(devices[0].cam_idx, cv.CAP_DSHOW)
    if not stream.isOpened():
        stream.release()
        raise RuntimeError("无法打开 FF-Camera，请关闭占用相机的其他程序。")
    stream.set(cv.CAP_PROP_FRAME_WIDTH, SIZE[0])
    stream.set(cv.CAP_PROP_FRAME_HEIGHT, SIZE[1])
    return stream


class Detector:
    def __init__(self, model_path):
        opts = ort.SessionOptions()
        opts.intra_op_num_threads = 4
        opts.add_session_config_entry("session.intra_op.allow_spinning", "0")
        self.net = ort.InferenceSession(str(model_path), sess_options=opts,
                                        providers=["CPUExecutionProvider"])
        node, = self.net.get_inputs()
        self.input = node.name
        if node.shape != [1, 3, 384, 640]:
            raise ValueError("模型输入尺寸与本程序不符。")
        self.font = ImageFont.truetype(str(Path(os.environ["WINDIR"]) / "Fonts" / "msyhbd.ttc"), 25)

    def predict(self, frame):
        if frame.shape != (SIZE[1], SIZE[0], 3):
            raise RuntimeError("FF-Camera 未提供 1280 × 720 彩色画面。")
        # 与原模型的等比例缩放、上下各 12 像素填充和 RGB 归一化一致。
        small = cv.resize(frame, (640, 360), interpolation=cv.INTER_LINEAR)
        padded = cv.copyMakeBorder(small, 12, 12, 0, 0, cv.BORDER_CONSTANT, value=(114, 114, 114))
        blob = np.ascontiguousarray(padded[:, :, ::-1].transpose(2, 0, 1)[None], dtype=np.float32)
        blob /= 255
        output, = self.net.run(None, {self.input: blob})
        rows = output[0]
        boxes = rows[rows[:, 4] > CONFIDENCE]
        boxes[:, [0, 2]] = np.clip(boxes[:, [0, 2]] * 2, 0, SIZE[0])
        boxes[:, [1, 3]] = np.clip((boxes[:, [1, 3]] - 12) * 2, 0, SIZE[1])
        return boxes

    def overlay(self, frame, boxes):
        if not len(boxes):
            return frame
        image = Image.fromarray(cv.cvtColor(frame, cv.COLOR_BGR2RGB))
        canvas = ImageDraw.Draw(image)
        for x1, y1, x2, y2, score, cls in boxes:
            name, color = LABELS[int(cls)]
            canvas.rectangle((x1, y1, x2, y2), outline=color, width=4)
            label = f"{name}  {score:.1%}"
            w = round(canvas.textlength(label, font=self.font)) + 20
            left, top = min(round(x1), image.width - w), max(0, round(y1) - 41)
            canvas.rectangle((left, top, left + w, top + 41), fill=color)
            canvas.text((left + 10, top + 8), label, fill="white", font=self.font, anchor="lt")
        return cv.cvtColor(np.asarray(image), cv.COLOR_RGB2BGR)
