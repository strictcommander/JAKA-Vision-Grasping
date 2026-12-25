"""导出带分类别非极大值抑制的三球检测模型，并与原始权重对照。"""

import argparse
import os
from pathlib import Path

os.environ["YOLO_OFFLINE"] = "true"
os.environ["YOLO_AUTOINSTALL"] = "false"
os.environ["ULTRALYTICS_SAFE_LOAD"] = "true"

import cv2
import numpy as np
import onnx
import onnxruntime as ort
from ultralytics import YOLO
from vision import CONFIDENCE

ROOT = Path(__file__).resolve().parents[2] / "识别模型"


def export(directory):
    directory = directory.resolve()
    directory.mkdir(parents=True, exist_ok=True)
    output = directory / "balls.onnx"
    if output.exists():
        raise FileExistsError(f"输出文件已存在，请使用新的构建目录：{output}")
    model = YOLO((ROOT / "balls_26n_table.pt").resolve(strict=True))
    if model.names != {0: "tennis", 1: "pingpong", 2: "baseball"}:
        raise ValueError(f"权重类别与程序不符：{model.names}")

    # 与台面标定窗口使用相同的置信度，并读取此版本实际使用的重叠阈值。
    photo = cv2.imdecode(np.fromfile(ROOT / "USB三球识别实拍.jpg", np.uint8), cv2.IMREAD_COLOR)
    if photo is None or photo.shape != (720, 1280, 3):
        raise ValueError("缺少 1280×720 的对照照片")
    samples = []
    for frame in (photo, np.zeros_like(photo)):
        result = model.predict(frame, device="cpu", imgsz=640, conf=CONFIDENCE,
                               save=False, verbose=False)[0]
        # 1280×720 按比例缩小一半，补至 32 的倍数。
        small = cv2.resize(frame, (640, 360), interpolation=cv2.INTER_LINEAR)
        padded = cv2.copyMakeBorder(small, 12, 12, 0, 0, cv2.BORDER_CONSTANT, value=(114,) * 3)
        rgb = padded[:, :, ::-1].transpose(2, 0, 1)
        tensor = np.ascontiguousarray(rgb[None], dtype=np.float32) / 255.0
        np.testing.assert_array_equal(tensor, model.predictor.preprocess([frame]).numpy())
        samples.append((tensor, result.boxes.data.numpy()))
    args = model.predictor.args
    if model.predictor.model.end2end or args.agnostic_nms:
        raise ValueError("训练权重的检测分支或预测设置已变化，请检查导出参数")
    print(f"置信度阈值 {args.conf}，同类重叠阈值 {args.iou}，最多输出 {args.max_det} 个检测框")

    # 导出器按模型路径命名，仅读写构建目录中的 ONNX，不复制或改动原始权重。
    model.model.pt_path = str(output.with_suffix(".pt"))
    exported = model.export(format="onnx", device="cpu", imgsz=(384, 640), batch=1,
                            dynamic=False, simplify=False, opset=17, nms=True,
                            conf=args.conf, iou=args.iou, max_det=args.max_det)
    if Path(exported).resolve() != output:
        raise RuntimeError(f"导出路径与预期不一致：{exported}")
    onnx.checker.check_model(str(output))
    session = ort.InferenceSession(str(output), providers=["CPUExecutionProvider"])
    for tensor, reference in samples:
        boxes, = session.run(None, {"images": tensor})
        if boxes.shape != (1, args.max_det, 6):
            raise ValueError(f"输出形状异常：{boxes.shape}")
        detected = boxes[0, boxes[0, :, 4] > args.conf]
        detected[:, [0, 2]] = np.clip(detected[:, [0, 2]] * 2, 0, 1280)
        detected[:, [1, 3]] = np.clip((detected[:, [1, 3]] - 12) * 2, 0, 720)
        np.testing.assert_array_equal(detected[:, 5], reference[:, 5])
        np.testing.assert_allclose(detected[:, :4], reference[:, :4], atol=0.01, rtol=0)
        np.testing.assert_allclose(detected[:, 4], reference[:, 4], atol=1e-5, rtol=0)
        print(f"检测到 {len(detected)} 个目标，各列最大差值",
              np.abs(detected - reference).max(axis=0, initial=0).tolist())


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path, help="构建目录")
    export(parser.parse_args().directory)
