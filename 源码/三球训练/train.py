"""在用户的三球权重基础上，用新标注的正样本微调。"""

import os
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2] / "识别模型"
WORK = Path(sys.argv[1]).resolve()
os.environ.update(YOLO_CONFIG_DIR=str(WORK/"cfg"), MPLCONFIGDIR=str(WORK/"mpl"),
                  YOLO_OFFLINE="true", YOLO_AUTOINSTALL="false", ULTRALYTICS_SAFE_LOAD="true")

import torch
from ultralytics import YOLO


def main():
    if not torch.cuda.is_available():
        raise RuntimeError("需要可用的 CUDA 设备")
    model = YOLO(ROOT / "balls_26n_best.pt")
    if model.names != {0: "tennis", 1: "pingpong", 2: "baseball"}:
        raise ValueError(model.names)
    print("训练设备", torch.cuda.get_device_name(0), "权重类别", model.names)
    # 不做拼接、混合或背景合成。保留原模型的类别和输出分支。
    model.train(data=str(WORK/"dataset"/"data.yaml"), project=str(WORK/"runs"), name="three_balls",
                device=0, workers=0, cache=False, imgsz=640, batch=8, epochs=36, patience=12,
                freeze=10, seed=24, deterministic=True, amp=False, plots=False, verbose=False,
                optimizer="AdamW", lr0=0.00045, lrf=0.05, cos_lr=True, nbs=16, warmup_epochs=2.0,
                hsv_h=0.01, hsv_s=0.25, hsv_v=0.25, degrees=9, scale=0.16,
                translate=0.05, fliplr=0.5, mosaic=0.0, close_mosaic=0, mixup=0, copy_paste=0,
                save=True, save_period=-1)
    best = model.trainer.best
    print("已完成训练",best,YOLO(best).names)


if __name__ == "__main__":
    main()
