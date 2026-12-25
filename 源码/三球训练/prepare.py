"""将原视频中的人工标框转换为三类 YOLO 数据，按时间分组。"""

import csv
import sys
from collections import Counter, defaultdict
from pathlib import Path
import cv2

work, video = map(Path, sys.argv[1:3])
dataset = work / "dataset"
data = defaultdict(dict)
for part in ("head", "mid", "end"):
    with (work / (part + ".csv")).open(encoding="utf-8-sig", newline="") as src:
        for row in csv.DictReader(src):
            i, k = int(row["frame"]), int(row["cls"])
            x, y, u, v = (float(row[t]) for t in ("x1", "y1", "x2", "y2"))
            if not (0 <= x < u <= 640 and 0 <= y < v <= 360 and k in range(3) and k not in data[i]):
                raise ValueError(row)
            data[i][k] = (x, y, u, v)


def partition(i):
    # 在各段间保留时间间隔，验证集选模型，最后一段只作独立测试。
    if i <= 850:
        return "train"
    if 880 <= i <= 1011:
        return "val"
    if i >= 1055:
        return "test"
    return None


cap = cv2.VideoCapture(str(video))
if not cap.isOpened() or int(cap.get(cv2.CAP_PROP_FRAME_COUNT)) != 1225:
    raise ValueError("录像与人工标注不匹配")
counts = {k: Counter() for k in ("train", "val", "test")}
dataset.mkdir(exist_ok=False)
for key in counts:
    for kind in ("images", "labels"):
        (dataset / kind / key).mkdir(parents=True)
with (dataset / "annotations.csv").open("x", encoding="utf-8", newline="") as f:
    table = csv.writer(f)
    table.writerow(["frame", "split", "cls", "x1_1920", "y1_1080", "x2_1920", "y2_1080"])
    for i in range(max(data)+1):
        ok, frame = cap.read()
        if not ok or frame.shape != (1080, 1920, 3):
            raise RuntimeError(f"读取原视频第 {i} 帧失败")
        split = partition(i)
        if i not in data or not split:
            continue
        items = []
        for k, (x,y,u,v) in sorted(data[i].items()):
            box = ((x+u)/1280, (y+v)/720, (u-x)/640, (v-y)/360)
            items.append(str(k) + " " + " ".join(f"{a:.9f}" for a in box))
            table.writerow([i, split, k, x*3, y*3, u*3, v*3])
            counts[split][k] += 1
        if not items:
            raise ValueError(f"第 {i} 帧无目标")
        stem = f"f{i:04d}"
        ok, encoded = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, 96])
        if not ok:
            raise RuntimeError("图像编码失败")
        (dataset / "images" / split / (stem+".jpg")).write_bytes(encoded.tobytes())
        (dataset / "labels" / split / (stem+".txt")).write_text("\n".join(items)+"\n", encoding="ascii")
        counts[split]["frames"] += 1
cap.release()
for key, count in counts.items():
    if not all(count[k] for k in range(3)):
        raise ValueError(f"{key} 缺少球类")
    print(key,dict(count))
(dataset / "data.yaml").write_text(
    f"path: {dataset.as_posix()}\ntrain: images/train\nval: images/val\ntest: images/test\n"
    "names: [tennis, pingpong, baseball]\n", encoding="utf-8")
